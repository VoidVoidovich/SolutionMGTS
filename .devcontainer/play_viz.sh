#!/usr/bin/env bash
# Работает и при запуске из неинтерактивного Bash.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /opt/unitree_msgs/local_setup.bash
if [[ -n "${ROS_WS:-}" && -r "$ROS_WS/install/local_setup.bash" ]]; then
    source "$ROS_WS/install/local_setup.bash"
fi
exec /usr/bin/python3 /opt/go2_playback/play_viz.py "$@"
