#!/usr/bin/env bash
# =============================================================================
# 01_build_map.sh —— 建图（对应 PPT 8.4.2 节）
# =============================================================================
# 一条命令拉起：Gazebo 世界 + 机器人 + ros_gz_bridge + robot_state_publisher
#               + RViz2 + slam_toolbox + 自动巡场
#
# 用法：
#   bash 01_build_map.sh                  # 有桌面：开窗口
#   bash 01_build_map.sh headless:=true   # 服务器/无桌面：只开仿真服务
#   bash 01_build_map.sh use_rviz:=false  # 省内存
#   bash 01_build_map.sh autostart_drive:=false   # 自己用 RViz 手动开
# =============================================================================
set -eo pipefail
WS="$HOME/slam_nav_ws"
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

echo "--------------------------------------------------------------"
echo " 建图开始。接下来 2-3 分钟会自动发生："
echo "   1) Gazebo 加载 12x10 m 场地（外墙 + 中央块 + 4 根柱子）"
echo "   2) 小车从西南角落下，激光开始扫"
echo "   3) slam_toolbox 激活，/map 从空白逐格长出来"
echo "   4) 车沿走廊逆时针跑 2 圈，最后一圈触发回环闭合"
echo ""
echo " 怎么确认它真的在干活（另开一个终端）："
echo "   ros2 topic hz /scan                  # 应稳定 ~10 Hz"
echo "   ros2 lifecycle get /slam_toolbox     # 必须是 active [3]"
echo "   ros2 topic echo /map --once | head   # 能看到 data 数组"
echo "--------------------------------------------------------------"
ros2 launch nav_car build_map.launch.py "$@"
