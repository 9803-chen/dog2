#!/usr/bin/env bash
TERRAIN_WS=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /home/robot/project_code/official_repos/indoor_ws/env.sh
source "$TERRAIN_WS/install/local_setup.bash"
export ROS_DOMAIN_ID=102 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$TERRAIN_WS/ros_logs"
export PYTHONPATH="/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
mkdir -p "$ROS_LOG_DIR"
