#!/usr/bin/env bash
# =============================================================================
# 05_navigate.sh —— 用自建地图做导航（对应 PPT 8.7 节）
# =============================================================================
# 起来的东西：仿真 + 桥接 + RSP + RViz + Nav2 全家桶（AMCL/planner/controller/bt）
# 然后自动依次发 3 个目标点，并记录实际轨迹到 /tmp/nav_track.csv
#
# ★ 这一条脚本里最容易踩的坑：忘了关 slam_toolbox。
#   本脚本已通过 use_slam:=false 处理，两个 map→odom 发布者绝不会同时存在。
# =============================================================================
set -eo pipefail
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
WS="$HOME/slam_nav_ws"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

MAP="$WS/src/nav_car/maps/nav_map.yaml"
[ -f "$MAP" ] || { echo "❌ 找不到 $MAP，先跑 03_save_map.sh"; exit 1; }

ros2 launch nav_car nav_demo.launch.py map_file:="$MAP" "${@}" &
LAUNCH_PID=$!
trap 'kill $LAUNCH_PID 2>/dev/null || true' EXIT

echo "→ 等 Nav2 激活（约 20 s）..."
sleep 20
ros2 lifecycle get /amcl 2>/dev/null || true

echo "→ 开始发目标点"
ros2 run nav_car goto_goals.py --ros-args -p csv_out:=/tmp/nav_track.csv
echo "→ 轨迹已写到 /tmp/nav_track.csv（画图脚本见课件 06_plots.py）"
