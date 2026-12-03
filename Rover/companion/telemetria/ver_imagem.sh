#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
# Use system ROS/Qt rather than libraries injected by Conda or VS Code Snap.
unset GTK_PATH GTK_EXE_PREFIX GIO_MODULE_DIR QT_PLUGIN_PATH QT_QPA_PLATFORM_PLUGIN_PATH
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROVER_REAL_DOMAIN_ID:-20}
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
exec /opt/ros/jazzy/bin/rviz2 -d "$here/apriltag.rviz" --ros-args -r __node:=rviz_apriltag
