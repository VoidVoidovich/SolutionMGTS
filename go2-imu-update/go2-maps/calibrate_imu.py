#!/usr/bin/env python3
"""Estimate Go2 IMU extrinsics and biases on one bag; evaluate frozen parameters on another."""
import argparse
from pathlib import Path

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
from nav_msgs.msg import Odometry
from go2_frames import BASE, IMU, ODOM, RAW, open_bag, quat_from_matrix, rotate, stamp_ns, xyz, xyzw

DT = 0.005
G = 9.80665


def fit_rotation(source, target):
    u, s, vt = np.linalg.svd((target-target.mean(0)).T @ (source-source.mean(0)))
    if s[-1] < 1e-4 * s[0] or s[0] <= 0:
        raise ValueError('Недостаточное возбуждение по трём осям.')
    return u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt


def cloud_rows(m):
    fields = {f.name: f for f in m.fields}
    names = ['x', 'y', 'z', 'time', 'intensity', 'ring']
    codes = {1:'i1', 2:'u1', 3:'i2', 4:'u2', 5:'i4', 6:'u4', 7:'f4', 8:'f8'}
    dt = np.dtype(dict(names=names, formats=[('>' if m.is_bigendian else '<')+codes[fields[k].datatype] for k in names],
                       offsets=[fields[k].offset for k in names], itemsize=m.point_step))
    rows = np.ndarray((m.height, m.width), dtype=dt, buffer=m.data, strides=(m.row_step, m.point_step))
    return rows.ravel()


def read_samples(path):
    reader = open_bag(path, [IMU, ODOM, RAW, BASE])
    imu, odom, source, target = [], [], [], []
    pending = {RAW:{}, BASE:{}}
    pairs = 0
    next_pair = 0
    while reader.has_next():
        topic, raw, recorded = reader.read_next()
        if topic in (RAW, BASE):
            # Subsample pairs across the entire traversal; the calibrated geometry is rigid.
            if recorded < next_pair:
                continue
            m = deserialize_message(raw, PointCloud2)
            if m.header.frame_id != ('utlidar_lidar' if topic == RAW else 'base_link'):
                raise ValueError('Неожиданный кадр облака')
            key = stamp_ns(m.header.stamp)
            pending[topic][key] = cloud_rows(m)
            if key not in pending[BASE] or key not in pending[RAW]:
                if len(pending[topic]) > 30:
                    del pending[topic][min(pending[topic])]
                continue
            a, b = pending[RAW][key], pending[BASE][key]
            _, ia, ib = np.intersect1d(a['time'], b['time'], return_indices=True)
            unique_a, counts_a = np.unique(a['time'], return_counts=True)
            unique_b, counts_b = np.unique(b['time'], return_counts=True)
            good = ((a['ring'][ia] == b['ring'][ib]) & (a['intensity'][ia] == b['intensity'][ib])
                    & np.isin(a['time'][ia], unique_a[counts_a == 1]) & np.isin(b['time'][ib], unique_b[counts_b == 1]))
            x = np.column_stack([a[k][ia][good] for k in ('x','y','z')])
            y = np.column_stack([b[k][ib][good] for k in ('x','y','z')])
            finite = np.isfinite(x).all(1) & np.isfinite(y).all(1)
            if finite.sum() >= 10:
                source.append(x[finite]); target.append(y[finite]); pairs += 1
            pending = {RAW:{}, BASE:{}}
            next_pair = recorded + 1_000_000_000
        elif topic == IMU:
            m = deserialize_message(raw, Imu)
            if m.header.frame_id != 'utlidar_imu':
                raise ValueError('Неожиданный кадр IMU')
            imu.append([stamp_ns(m.header.stamp)*1e-9, recorded*1e-9, *xyz(m.angular_velocity), *xyz(m.linear_acceleration)])
        else:
            m = deserialize_message(raw, Odometry)
            if (m.header.frame_id,m.child_frame_id) != ('odom','base_link'):
                raise ValueError('Неожиданные кадры одометрии')
            odom.append([stamp_ns(m.header.stamp)*1e-9, recorded*1e-9, *xyz(m.twist.twist.angular),
                         *xyz(m.twist.twist.linear), *xyzw(m.pose.pose.orientation)])
    if not source or not imu or not odom:
        raise ValueError('Недостаточно пар облаков, IMU или одометрии')
    return np.array(imu), np.array(odom), np.vstack(source).astype(float), np.vstack(target).astype(float), pairs


def interp(t, a, columns):
    return np.column_stack([np.interp(t, a[:,0], v) for v in a[:,columns].T])


def smooth(a, sigma):
    k = np.arange(-int(4*sigma/DT), int(4*sigma/DT)+1) * DT
    w = np.exp(-0.5*(k/sigma)**2)
    return np.apply_along_axis(lambda v: np.convolve(v,w/w.sum(),mode='same'),0,a)


def skew(v):
    m = np.zeros((len(v),3,3)); x,y,z=v.T
    m[:,0,1],m[:,0,2],m[:,1,0],m[:,1,2],m[:,2,0],m[:,2,1] = -z,y,z,-x,-y,x
    return m


def dynamics(w, v, g_body, force, sigma):
    angular_accel = np.gradient(smooth(w,sigma),DT,axis=0)
    vdot = np.gradient(smooth(v,sigma),DT,axis=0)
    W = skew(w)
    A = skew(angular_accel) + smooth(W @ W,sigma)
    y = smooth(force-g_body-np.cross(w,v),sigma) - vdot
    # Discard boundaries of the differentiated and smoothed series.
    return A[150:-150], y[150:-150]


def fit_lever(A,y):
    D = np.concatenate([A,np.tile(np.eye(3),(len(A),1,1))],axis=2)
    use = np.ones(len(y),bool)
    for i in range(3):
        p, _, rank, _ = np.linalg.lstsq(D[use].reshape(-1,6),y[use].ravel(),rcond=None)
        if rank < 6:
            raise ValueError('Задача оценки плеча вырождена.')
        if i < 2:
            err = np.linalg.norm(y - D @ p,axis=1)
            use &= err <= np.quantile(err[use],.97)
    return p[:3]


def rms(v):
    return float(np.sqrt(np.mean(np.sum(v*v,axis=1))))


def solve(path, fixed=None):
    im, od, x, y, pairs = read_samples(path)
    for a in (im, od):
        if not np.isfinite(a).all() or (np.diff(a[:,0])<=0).any() or np.diff(a[:,0]).max() > .1:
            raise ValueError('Разрыв, нечисловые данные или немонотонное время IMU/одометрии')
    t = np.arange(max(im[0,0],od[0,0])+.5,min(im[-1,0],od[-1,0])-.5,DT)
    if len(t) < 1000:
        raise ValueError('Слишком короткая запись')
    gyro, acc = interp(t,im,slice(2,5)), interp(t,im,slice(5,8))
    w, v = interp(t,od,slice(2,5)), interp(t,od,slice(5,8))
    inv_q = od[:,8:12].copy(); inv_q[:,:3] *= -1
    gravity = interp(t,np.column_stack([od[:,0],rotate(inv_q,np.array([0,0,G]))]),slice(1,4))
    sgyro, sw = smooth(gyro,.015), smooth(w,.015)
    sel = slice(100,-100)
    R = fit_rotation(sgyro[sel],sw[sel])
    lidar = fit_rotation(x,y)
    trans = y.mean(0) - lidar @ x.mean(0)
    quiet = ((np.linalg.norm(w,axis=1)<.06) & (np.linalg.norm(v,axis=1)<.06) &
             (np.linalg.norm(gyro,axis=1)<.06) & (abs(np.linalg.norm(acc,axis=1)-G)<.55))
    quiet = np.convolve(quiet.astype(int),np.ones(100,dtype=int),'same')==100
    if quiet.sum()*DT < 1:
        raise ValueError('Для оценки смещения нужно больше неподвижных данных')
    bg = np.median(gyro[quiet],axis=0)
    ba = np.median((acc - gravity @ R)[quiet],axis=0)
    settings = [.025,.05,.1]
    candidates = []
    for s in settings:
        A, b = dynamics(w,v,gravity,(acc-ba)@R.T,s)
        candidates.append(fit_lever(A,b))
    r = candidates[1]
    cal = {'base_from_sensor':{},'bias_in_imu':{'gyro_rad_s':bg.tolist(),'accel_m_s2':ba.tolist()}}
    for frame,pos,mat in [('utlidar_imu',r,R),('utlidar_lidar',trans,lidar)]:
        cal['base_from_sensor'][frame]={'xyz_m':pos.tolist(),'quaternion_xyzw':quat_from_matrix(mat).tolist()}
    used = fixed or cal
    ie, le = (used['base_from_sensor'][k] for k in ('utlidar_imu','utlidar_lidar'))
    Rused = rotate(ie['quaternion_xyzw'],np.eye(3)).T
    gyro_bias = np.asarray(used['bias_in_imu']['gyro_rad_s'])
    acc_bias = np.asarray(used['bias_in_imu']['accel_m_s2'])
    err_lidar = np.linalg.norm(rotate(le['quaternion_xyzw'],x)+le['xyz_m']-y,axis=1)
    A,b = dynamics(w,v,gravity,(acc-acc_bias)@Rused.T,.05)
    relative = np.clip((np.trace(Rused.T@R)-1)/2,-1,1)
    metrics = {
        'input':Path(path).name, 'imu_samples':len(im),'odom_samples':len(od),
        'cloud_pairs':pairs, 'matched_returns':len(x), 'static_window_total_s':float(quiet.sum()*DT),
        'median_bag_minus_header_s':{'imu':float(np.median(im[:,1]-im[:,0])),'odom':float(np.median(od[:,1]-od[:,0]))},
        'gyro_vector_rmse_rad_s':{'axes_as_recorded':rms(sgyro[sel]-sw[sel]),
            'rotated_and_debiased':rms((sgyro[sel]-gyro_bias)@Rused.T-sw[sel])},
        'quiet_specific_force_vector_rmse_m_s2':{'rotated':rms(acc[quiet]@Rused.T-gravity[quiet]),
            'rotated_and_debiased':rms((acc[quiet]-acc_bias)@Rused.T-gravity[quiet])},
        'lidar_p95_point_residual_m':float(np.quantile(err_lidar,.95)),
        'imu_rotation_refit_difference_deg':float(np.degrees(np.arccos(relative))),
        'lever_refit_xyz_m_by_smoothing_s':{str(s):p.tolist() for s,p in zip(settings,candidates)},
        'lever_refit_difference_m':float(np.linalg.norm(r-np.asarray(ie['xyz_m']))),
        'accel_dynamics_vector_rmse_m_s2':{'zero_lever':rms(b),'estimated_lever':rms(b-A@ie['xyz_m'])},
    }
    return cal, metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('training',type=Path)
    parser.add_argument('--validation',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    if args.training.resolve()==args.validation.resolve(): parser.error('Требуются два разных прохода')
    cal, metrics=solve(args.training)
    _, test=solve(args.validation, fixed=cal)
    args.out.mkdir(parents=True,exist_ok=False)
    cal['fitted_on']=args.training.name
    for name,data in [('imu_calibration.yaml',cal),('calibration_metrics.yaml',{'fit':metrics,'held_out':test})]:
        (args.out/name).write_text(yaml.safe_dump(data,sort_keys=False),encoding='utf-8')


if __name__=='__main__':
    main()
