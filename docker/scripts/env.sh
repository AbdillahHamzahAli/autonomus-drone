# Environment untuk semua shell di container
source /opt/ros/jazzy/setup.bash
[[ -f /opt/px4_ros/install/setup.bash ]] && source /opt/px4_ros/install/setup.bash
[[ -f /opt/openvins/install/setup.bash ]] && source /opt/openvins/install/setup.bash
[[ -f /project/ws/install/setup.bash ]] && source /project/ws/install/setup.bash

export PX4_DIR=/opt/PX4-Autopilot
export PX4_BUILD=$PX4_DIR/build/px4_sitl_default
export PROJECT_DIR=/project

# USER tetap + loopback: tanpa ini gz-transport bisa memilih interface VPN dan data tidak mengalir
export USER=${USER:-ros}
export GZ_PARTITION=${GZ_PARTITION:-autonomus_drone}
export GZ_IP=${GZ_IP:-127.0.0.1}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}

export GZ_SIM_RESOURCE_PATH=/project/sim/models:/project/sim/worlds:$PX4_DIR/Tools/simulation/gz/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PX4_BUILD/src/modules/simulation/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SERVER_CONFIG_PATH=$PX4_DIR/src/modules/simulation/gz_bridge/server.config
export YOLO_CONFIG_DIR=/home/ros/.config/Ultralytics
