#!/usr/bin/env bash
# 干净重启 SLAM 建图三件套（Gazebo + slam_toolbox + RViz）
# 用途：地图被污染或巡场跑飞后，重建一份干净的地图，界面重新拉起且不关闭
set -eo pipefail

export DISPLAY=:0
export XDG_RUNTIME_DIR=/run/user/1000
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
# ★ XAUTHORITY 必须带上：缺它 gz GUI 的 EGL 建不出 dri2 screen，
#   现象是窗口在、里面一片空白，日志里刷 "failed to create dri2 screen / driver (null)"
export XAUTHORITY=/run/user/1000/gdm/Xauthority
# ★ 本机（GB10/ARM + NVIDIA）用默认 ogre 引擎会掉回软件渲染，
#   必须显式指定 ogre2，recon3d 那套能正常出画面就是因为它带了 --render-engine ogre2
export GZ_SIM_RENDER_ENGINE=ogre2
export ROS_DOMAIN_ID=48
export GZ_PARTITION=w0809course

WS="$HOME/slam_nav_ws"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

# 清掉本工作空间的残留（方括号规避匹配到自己）
pkill -f '[b]uild_map.launch.py' 2>/dev/null || true
pkill -f '[s]lam_toolbox'        2>/dev/null || true
pkill -f '[s]lam_build.rviz'     2>/dev/null || true
pkill -f 'nav_car/share/nav_car/worlds' 2>/dev/null || true
pkill -f '[o]dom_tf.py'          2>/dev/null || true
sleep 4

exec ros2 launch nav_car build_map.launch.py headless:=false use_rviz:=true autostart_drive:=true
