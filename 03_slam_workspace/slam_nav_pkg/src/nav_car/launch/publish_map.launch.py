#!/usr/bin/env python3
# =============================================================================
# publish_map.launch.py —— 第 8 章 8.4.4 节：把保存好的地图发布出去
# =============================================================================
# 对应 PPT 第 82-85 页的 publish_map.launch.py：
#   ① 起 RViz2（带配置）
#   ② 延时 5 s 后起 map_server
#   ③ 同时起 lifecycle_manager，把 map_server 从 unconfigured 拉到 active
#
# ★ 为什么必须有那 5 秒延时（PPT 特意强调过，这里给出可复现的理由）：
#   map_server 是**生命周期节点**，而且它只在地图加载完成的那一瞬间发一次
#   /map（latched 语义靠 QoS transient_local 兜底，但 RViz 必须先订阅上）。
#   RViz 冷启动要 3-5 s，如果两者同时起，RViz 订阅晚于发布 →
#   RViz 里永远是空白，学生以为地图没保存成功。
#
# 用法：
#   ros2 launch nav_car publish_map.launch.py
#   ros2 launch nav_car publish_map.launch.py map_file:=/abs/path/nav_map.yaml
# =============================================================================
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('nav_car')
    # 默认用包里 maps/ 下 03_save_map.sh 保存出来的那张图
    default_map = os.path.join(pkg, 'maps', 'nav_map.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'nav.rviz')

    map_file = LaunchConfiguration('map_file')

    # ---------- ① RViz2 ----------
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz',
        arguments=['-d', rviz_cfg], output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ---------- ② map_server ----------
    # 只是"创建"了这个生命周期节点，此时状态是 unconfigured，
    # 不会发布任何东西 —— 这一步单独跑，`ros2 topic list` 里看不到 /map，
    # 正是 PPT 第 75 页说"只能手动输入 /map"的原因。
    map_server = Node(
        package='nav2_map_server', executable='map_server',
        name='map_server', output='screen',
        parameters=[{'yaml_filename': map_file,
                     'use_sim_time': True}],
    )

    # ---------- ③ 生命周期管理器 ----------
    # autostart=True  + node_names=[map_server]
    #   → 自动依次调用 configure 和 activate，map_server 进入 active 才发 /map。
    # 这等价于手敲两条命令：
    #   ros2 lifecycle set /map_server configure
    #   ros2 lifecycle set /map_server activate
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map', output='screen',
        parameters=[{'use_sim_time': True},
                    {'autostart': True},
                    {'node_names': ['map_server']}],
    )

    # ---------- 延时 5 s：先让 RViz 订阅上，再发地图 ----------
    delayed = TimerAction(period=5.0, actions=[map_server, lifecycle])

    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value=default_map,
                              description='要发布的地图 yaml 绝对路径'),
        rviz,
        delayed,
    ])
