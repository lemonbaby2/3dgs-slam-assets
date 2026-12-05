#!/usr/bin/env bash
# =============================================================================
# 03_save_map.sh —— 保存地图（对应 PPT 8.4.3 节）
# =============================================================================
# map_saver_cli 会生成两个文件，缺一不可：
#   nav_map.pgm   ← 图像本体（黑=障碍，白=空闲，灰=未知）
#   nav_map.yaml  ← 元数据（分辨率 / 原点 / 阈值），map_server 靠它读图
#
# ★ 保存位置 = 你**当前所在目录**，不是包目录。所以先 cd 进 maps/。
#   这是 PPT 第 65 页强调的"地图保存在运行 launch 的终端所在位置"。
# =============================================================================
set -eo pipefail
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
WS="$HOME/slam_nav_ws"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

SAVE_DIR="${1:-$WS/src/nav_car/maps}"
NAME="${2:-nav_map}"
mkdir -p "$SAVE_DIR"
cd "$SAVE_DIR"

echo "→ 保存到 $SAVE_DIR/$NAME.{pgm,yaml}"
# -f 指定名字（不带后缀）；不加 -f 会按时间戳命名 map_1725xxxxxx
ros2 run nav2_map_server map_saver_cli -f "$NAME"

echo ""
ls -lh "$NAME".* 2>/dev/null || echo "⚠️  没生成文件，检查 /map 有没有发布者"
echo ""
echo "yaml 内容（逐项含义见课件）："
cat "$NAME".yaml
