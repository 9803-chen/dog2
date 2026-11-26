#!/usr/bin/env bash
set -e
TERRAIN_WS=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$TERRAIN_WS/env.sh"
export NX_VGL_QUALITY=60
export NX_VGL_FPS=15
exec /home/robot/.local/bin/nx-gui rviz2 -d "$TERRAIN_WS/rk_desktop/live_navigation.rviz" --ros-args -p use_sim_time:=false -r __node:=live_navigation_rviz
