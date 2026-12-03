#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
source "$here/../../ros2/setup.bash"
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=23 ROS_LOCALHOST_ONLY=1 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROVER_REMOTE=${ROVER_REMOTE:-$(python3 "$(dirname -- "${BASH_SOURCE[0]}")/../../rede/rede_rover.py" ssh)}
export ROVER_CAMERA_URL=${ROVER_CAMERA_URL:-$(python3 "$here/../../rede/rede_rover.py" camera)}
exec python "$here/servidor.py" "$@"
