#!/usr/bin/env bash
# =============================================================================
# 04_publish_map.sh —— 发布地图（对应 PPT 8.4.4 节）
# =============================================================================
# 三种发布方式，这个脚本用第 3 种（launch 封装），并打印另外两种的手敲命令，
# 方便课堂现场演示"生命周期节点为什么要 activate"。
# =============================================================================
set -eo pipefail
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
WS="$HOME/slam_nav_ws"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

echo "--------------------------------------------------------------"
echo " 另外两种手敲方式（PPT 8.4.4 节，课堂可现场对比）："
echo ""
echo " 方式①：手动切生命周期"
echo "   ros2 run nav2_map_server map_server --ros-args \\"
echo "     --param yaml_filename:=$WS/src/nav_car/maps/nav_map.yaml"
echo "   ros2 lifecycle set /map_server configure"
echo "   ros2 lifecycle set /map_server activate"
echo ""
echo " 方式②：用 nav2_util 的 lifecycle_bringup 一步到位"
echo "   ros2 run nav2_util lifecycle_bringup map_server"
echo "--------------------------------------------------------------"
ros2 launch nav_car publish_map.launch.py \
  map_file:="$WS/src/nav_car/maps/nav_map.yaml" "${@}"
