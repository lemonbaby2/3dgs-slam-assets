#!/usr/bin/env bash
# =============================================================================
# 00_setup_workspace.sh —— 一键建工作空间 + 编译（22.04 / 24.04 / 26.04 通用）
# =============================================================================
# 这个脚本解决的是"每个学生的工作空间都不一样"的问题：
#   有人 ~/ros2_ws，有人 ~/ws，有人 ~/Desktop/xxx/src，路径一乱，
#   课件里所有的 get_package_share_directory 就全对不上了。
#
# 它的做法：
#   1) 自动认出系统版本（22.04 → Humble，24.04 → Jazzy，26.04 → Lyrical）
#   2) 在固定位置建 $HOME/slam_nav_ws/src
#   3) 把本压缩包里的 src/nav_car 拷进去（不覆盖已有改动，除非加 --force）
#   4) 检查依赖，缺什么打印一整行 apt 命令（不会自己 sudo）
#   5) colcon build --symlink-install
#   6) 打印必须 source 的那一行
#
# 用法：
#   bash 00_setup_workspace.sh              # 正常安装
#   bash 00_setup_workspace.sh --force      # 已存在也覆盖（重置成课件原样）
#   bash 00_setup_workspace.sh --deps-only  # 只打印依赖安装命令
# =============================================================================
set -eo pipefail
# ★ 不要写 set -u：ROS 的 setup.bash 会读未定义变量，-u 会让 source 直接失败
#   （报 AMENT_TRACE_SETUP_FILES: unbound variable），这是最常见的坑之一。

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$HOME/slam_nav_ws"
FORCE=0
DEPS_ONLY=0
for a in "$@"; do
  case "$a" in
    --force) FORCE=1 ;;
    --deps-only) DEPS_ONLY=1 ;;
    *) echo "未知参数: $a"; exit 1 ;;
  esac
done

echo "=============================================================="
echo " 第 8 章 slam_toolbox 建图与 Nav2 导航 —— 工作空间自动搭建"
echo "=============================================================="

# ---------- 1) 认系统版本 ----------
if [ -r /etc/os-release ]; then
  . /etc/os-release
  UBUNTU_VER="${VERSION_ID}"
else
  echo "❌ 读不到 /etc/os-release，这不是 Ubuntu？"; exit 1
fi

case "$UBUNTU_VER" in
  22.04) ROS_DISTRO_NAME="humble"  ; GZ_NOTE="Gazebo Fortress (gz-sim 7)"   ;;
  24.04) ROS_DISTRO_NAME="jazzy"   ; GZ_NOTE="Gazebo Harmonic (gz-sim 8) ← 本课件实测主线" ;;
  26.04) ROS_DISTRO_NAME="lyrical" ; GZ_NOTE="Gazebo Jetty/新版本（按 REP-2000 推导，需现场核对）" ;;
  *)
    echo "⚠️  未登记的 Ubuntu 版本: $UBUNTU_VER"
    echo "    本课件覆盖 22.04 / 24.04 / 26.04。若你是 20.04(foxy) 或 25.10，"
    echo "    请手动把 ROS_DISTRO_NAME 改成你的发行版名，其余步骤不变。"
    ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"
    GZ_NOTE="未知"
    ;;
esac

echo "→ 系统      : Ubuntu $UBUNTU_VER"
echo "→ ROS 2     : $ROS_DISTRO_NAME"
echo "→ Gazebo    : $GZ_NOTE"
echo "→ 工作空间  : $WS"

# ---------- 2) 依赖检查 ----------
# 22.04(Humble) 上 Gazebo 集成包历史上叫 ros-ign-*，24.04 起统一成 ros-gz-*。
# 这里两个都试，谁在就用谁，避免学生卡在"没有 ros_gz_sim 这个包"。
check_deps() {
  local missing=()
  for p in nav2_bringup nav2_map_server nav2_lifecycle_manager nav2_util \
           slam_toolbox rviz2 robot_state_publisher; do
    ros2 pkg prefix "$p" >/dev/null 2>&1 || missing+=("$p")
  done
  # Gazebo 侧：两种包名都探一次
  if ! ros2 pkg prefix ros_gz_sim >/dev/null 2>&1 && \
     ! ros2 pkg prefix ros_ign_gazebo >/dev/null 2>&1; then
    missing+=("ros_gz_sim(bridge)")
  fi
  printf '%s\n' "${missing[@]}"
}

echo ""
echo "→ 检查依赖 ..."
# 先 source 一下，可能学生已经装了只是没 source
if [ -f "/opt/ros/$ROS_DISTRO_NAME/setup.bash" ]; then
  source "/opt/ros/$ROS_DISTRO_NAME/setup.bash"
else
  echo "❌ /opt/ros/$ROS_DISTRO_NAME 不存在"
  echo "   请先装 ROS 2 $ROS_DISTRO_NAME："
  echo "   https://docs.ros.org/en/$ROS_DISTRO_NAME/Installation/Ubuntu-Install-Debs.html"
  exit 1
fi

MISSING="$(check_deps | grep -v '^$' || true)"

APT_PKGS="ros-$ROS_DISTRO_NAME-navigation2 ros-$ROS_DISTRO_NAME-nav2-bringup \
ros-$ROS_DISTRO_NAME-nav2-map-server ros-$ROS_DISTRO_NAME-nav2-lifecycle-manager \
ros-$ROS_DISTRO_NAME-slam-toolbox ros-$ROS_DISTRO_NAME-ros-gz \
ros-$ROS_DISTRO_NAME-ros-gz-sim ros-$ROS_DISTRO_NAME-ros-gz-bridge \
ros-$ROS_DISTRO_NAME-ros-gz-image ros-$ROS_DISTRO_NAME-tf2-ros \
ros-$ROS_DISTRO_NAME-robot-state-publisher ros-$ROS_DISTRO_NAME-rviz2"

if [ -n "$MISSING" ]; then
  echo ""
  echo "⚠️  缺少以下功能包："
  echo "$MISSING" | sed 's/^/     - /'
  echo ""
  echo "   请复制下面这一行执行（需要 sudo 密码）："
  echo ""
  echo "   sudo apt update && sudo apt install -y \\"
  echo "     $APT_PKGS"
  echo ""
  if [ "$ROS_DISTRO_NAME" = "humble" ]; then
    echo "   ※ 22.04 上如果 ros-gz-sim 装不上，改用 Ignition 版："
    echo "     sudo apt install -y ros-humble-ros-ign-gazebo ros-humble-ros-ign-bridge"
    echo "     （launch 文件里的包名要同步改成 ros_ign_gazebo / ros_ign_bridge）"
    echo ""
  fi
else
  echo "   ✅ 依赖齐全"
fi

[ "$DEPS_ONLY" = "1" ] && exit 0
[ -n "$MISSING" ] && { echo "依赖没装齐，先装再跑本脚本。"; exit 2; }

# ---------- 3) 建工作空间 ----------
if [ -d "$WS/src/nav_car" ] && [ "$FORCE" = "0" ]; then
  echo "→ $WS 已存在，保留现有代码（要重置请加 --force）"
else
  mkdir -p "$WS/src"
  rm -rf "$WS/src/nav_car"
  cp -r "$HERE/src/nav_car" "$WS/src/nav_car"
  echo "→ 已拷贝 nav_car 到 $WS/src/"
fi
# 地图目录要留空：学生自己建出来的地图不能被课件的旧图覆盖
mkdir -p "$WS/src/nav_car/maps"

# ---------- 4) 编译 ----------
cd "$WS"
echo ""
echo "→ colcon build（首次约 20-40 秒）..."
# --symlink-install：改 python/yaml 不用重编，学生调参效率高一个数量级
colcon build --symlink-install --packages-select nav_car

# ---------- 5) 打印后续命令 ----------
echo ""
echo "=============================================================="
echo "✅ 编译完成"
echo ""
echo "  ★ 每个新终端都必须先执行这一行（不执行就找不到包）："
echo "      source $WS/install/setup.bash"
echo ""
echo "  然后按顺序："
echo "      bash 01_build_map.sh       # 建图（跑到自动结束）"
echo "      bash 02_watch_map.sh       # 另开终端看地图 / TF / 覆盖率"
echo "      bash 03_save_map.sh        # 存成 nav_map.pgm + nav_map.yaml"
echo "      bash 04_publish_map.sh     # 发布地图（PPT 8.4.4 节）"
echo "      bash 05_navigate.sh        # 用建好的图做导航（PPT 8.7 节）"
echo "=============================================================="
