source /opt/ros/humble/setup.bash
source /opt/unitree_msgs/local_setup.bash
if [[ -n "${ROS_WS:-}" && -r "$ROS_WS/install/local_setup.bash" ]]; then
    source "$ROS_WS/install/local_setup.bash"
fi
alias ws='cd "$ROS_WS"'
alias cb='cd "$ROS_WS" && colcon build --symlink-install'
alias sw='source "$ROS_WS/install/local_setup.bash"'
