#!/usr/bin/env bash
# =============================================================================
# 02_watch_map.sh —— 建图过程中的"体检"（另开终端跑）
# =============================================================================
# 建图卡住时按这个顺序查，一步定位，不要瞎猜：
#   ① /scan 有没有数据   → 传感器/桥接问题
#   ② TF 链通不通        → map→odom→base_link 断在哪一段
#   ③ slam_toolbox 状态  → 生命周期节点没 active 就永远不出图
#   ④ /map 覆盖率        → 数字在涨 = 正常在建
# =============================================================================
set -eo pipefail
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
WS="$HOME/slam_nav_ws"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

echo "===== ① 话题频率（/scan 应 10 Hz，/odom 应 30 Hz）====="
timeout 6 ros2 topic hz /scan 2>&1 | head -3 || true
echo ""
echo "===== ② TF 链 ====="
echo "-- map→odom（slam_toolbox 发的修正量）--"
timeout 4 ros2 run tf2_ros tf2_echo map odom 2>&1 | head -6 || true
echo "-- odom→base_link（差速插件发的里程计）--"
timeout 4 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -6 || true
echo ""
echo "===== ③ slam_toolbox 生命周期（必须 active [3]）====="
ros2 lifecycle get /slam_toolbox || true
echo ""
echo "===== ④ 地图覆盖（每 5 秒打印一次）====="
for i in 1 2 3 4 5 6; do
  ros2 topic echo /map --once --field info.width 2>/dev/null | head -1 | \
    sed 's/^/  宽(格): /' || true
  sleep 5
done
