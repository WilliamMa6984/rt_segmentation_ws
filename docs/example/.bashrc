# ~/.bashrc: executed by bash(1) for non-login shells.


# ...
# ... other changes to .bashrc ...
# ...


source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/husarion_ws/install/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:~/ros2_ws/install/gz_ros2_control/lib

## Sourcing UGV SIM
source_ugv_sim() {
	export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:~/husarion_ws/install/gz_ros2_control/lib:~/husarion_ws/install/husarion_ugv_gazebo/lib
	export GAZEBO_MODEL_PATH="~/husarion_ws/src/uas_gazebo_sim/models:$GAZEBO_MODEL_PATH"
}
source_uav_sim() {
	export GAZEBO_MODEL_PATH="~/PX4-Autopilot/Tools/simulation/gz/models:$GAZEBO_MODEL_PATH"
	export GAZEBO_WORLD_PATH="~/PX4-Autopilot/Tools/simulation/gz/worlds:$GAZEBO_WORLD_PATH"
}
## UGV Sim nav shutdown 
function tmux-close() {
  local session
  session=$(tmux display-message -p "#S")
  for pane in $(tmux list-panes -a -F "#{session_name}:#{window_index}.#{pane_index}" \
                 | grep "^${session}:"); do
    tmux send-keys -t "$pane" C-c
  done
  sleep 2
  for pane in $(tmux list-panes -a -F "#{session_name}:#{window_index}.#{pane_index}" \
                 | grep "^${session}:"); do
    tmux send-keys -t "$pane" C-c
  done
  sleep 2
  tmux kill-session -t "$session"
}

export PATH=$PATH:/opt/xtensa-esp-elf/bin/
export PX4_PATH=/home/will/PX4-Autopilot
export PX4_PATH=/home/will/PX4-Autopilot
#export ROS_DISCOVERY_SERVER=192.168.0.84:11811
export ROS_DISCOVERY_SERVER=TCPv4:[192.168.0.84]:12345
export ROS_SUPER_CLIENT=TRUE
echo "ROS_DISCOVERY_SERVER=$ROS_DISCOVERY_SERVER"
export ROS_RECV_IP=192.168.0.100
#export ROS_RECV_IP=192.168.1.40
echo "ROS_RECV_IP=$ROS_RECV_IP"
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
# export FASTDDS_DEFAULT_PROFILES_FILE=~/Software/rt_segmentation_ws/bridge_config/fastddsConfig.xml
