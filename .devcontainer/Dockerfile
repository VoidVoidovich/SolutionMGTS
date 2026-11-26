FROM osrf/ros:humble-desktop-full
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential ca-certificates cmake gdb git less nano htop tree sudo \
    python3-colcon-common-extensions python3-matplotlib python3-numpy python3-pip \
    python3-rosdep python3-vcstool python3-yaml \
    libgl1-mesa-dri libglx-mesa0 libxkbcommon-x11-0 mesa-utils \
    ros-humble-ament-cmake ros-humble-geometry-msgs ros-humble-rosidl-default-generators \
    ros-humble-rosidl-generator-dds-idl ros-humble-rosbag2 ros-humble-rosbag2-storage-mcap \
    ros-humble-rosbag2-storage-default-plugins ros-humble-rviz2 ros-humble-tf2-ros ros-humble-tf2-tools \
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-msgs ros-humble-nav2-map-server \
    ros-humble-slam-toolbox ros-humble-pcl-ros ros-humble-pcl-conversions \
    ros-humble-pointcloud-to-laserscan ros-humble-robot-localization \
    && rm -rf /var/lib/apt/lists/*

ARG UNITREE_REV=668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
RUN mkdir -p /tmp/unitree-build && cd /tmp/unitree-build && git init -q src \
    && git -C src fetch --depth=1 https://github.com/unitreerobotics/unitree_ros2.git "${UNITREE_REV}" \
    && git -C src checkout --detach FETCH_HEAD \
    && source /opt/ros/humble/setup.bash \
    && MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/cyclonedds_ws/src/unitree \
        --packages-select unitree_go unitree_api --executor sequential \
        --merge-install --install-base /opt/unitree_msgs \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && source /opt/unitree_msgs/local_setup.bash \
    && ros2 interface show unitree_go/msg/LowState >/dev/null \
    && ros2 interface show unitree_api/msg/Request >/dev/null \
    && cd / && rm -rf /tmp/unitree-build

ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd --gid "${USER_GID}" ros \
    && useradd --create-home --shell /bin/bash --uid "${USER_UID}" --gid "${USER_GID}" ros \
    && echo 'ros ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros

COPY bashrc_extra.sh /home/ros/.bashrc_extra
COPY play_viz.sh play_viz.py go2.rviz /opt/go2_playback/
RUN echo 'source ~/.bashrc_extra' >> /home/ros/.bashrc \
    && chmod 0755 /opt/go2_playback/play_viz.sh \
    && ln -s /opt/go2_playback/play_viz.sh /usr/local/bin/play-go2

ENV SHELL=/bin/bash
USER ros
CMD ["/bin/bash"]
