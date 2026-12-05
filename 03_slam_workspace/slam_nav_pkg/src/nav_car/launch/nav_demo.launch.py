#!/usr/bin/env python3
# =============================================================================
# nav_demo.launch.py —— 第 8 章 8.7 节：用自建地图做导航
# =============================================================================
# 和建图的区别只有两处，但这两处决定了整章的教学重点：
#
#   建图（build_map）           导航（nav_demo）
#   ─────────────────────      ──────────────────────────
#   slam_toolbox 存在           slam_toolbox 关闭
#   map→odom 由 SLAM 现算       map→odom 由 AMCL 查表算
#   不需要地图文件              需要 nav_map.yaml
#
# ★ 两者绝不能同时开。slam_toolbox 和 AMCL 都发布 map→odom，
#   两个发布者抢同一个 TF 段，现象是：TF 树在时间里来回跳，
#   Nav2 报 "Timed out waiting for transform from base_link to map"，
#   RViz 的地图一秒钟闪好几次。这是第 8 章最容易被误判成"代码写错"的故障。
#
# 用法：
#   ros2 launch nav_car nav_demo.launch.py
#   ros2 launch nav_car nav_demo.launch.py headless:=true        # 服务器
#   ros2 launch nav_car nav_demo.launch.py map_file:=/abs/x.yaml
#
# 起来之后发目标点（两种方式，任选）：
#   RViz 里点 [2D Goal Pose] 拖箭头
#   ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
#       "{pose: {header: {frame_id: map}, pose: {position: {x: 4.0, y: 3.0}, \
#        orientation: {z: 1.0, w: 0.0}}}}"
# =============================================================================
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('nav_car')
    default_map = os.path.join(pkg, 'maps', 'nav_map.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'nav.rviz')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    map_file = LaunchConfiguration('map_file')

    # ---------- ① 复用建图的 launch：只开仿真 + 桥接 + RSP，不开 SLAM ----------
    # 这就是 DRY：同一个世界、同一台车、同一份桥接配置，
    # 保证"建图时看到的世界"和"导航时看到的世界"逐字节一致。
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch',
                                                   'build_map.launch.py')),
        launch_arguments={'headless': headless,
                          'use_rviz': 'false',
                          'use_slam': 'false',
                          'autostart_drive': 'false'}.items(),
    )

    # ---------- ② Nav2 全家桶 ----------
    # 用 nav2_bringup 的 bringup_launch.py，它一次拉起：
    #   map_server + amcl + planner_server + controller_server
    #   + behavior_server + bt_navigator + velocity_smoother + lifecycle_manager
    # slam:=False 是关键：bringup 里自带 "slam 还是 amcl" 的开关，
    # 写成 True 会去起 slam_toolbox，就和 AMCL 打架了。
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'),
                         'launch', 'bringup_launch.py')),
        launch_arguments={'map': map_file,
                          'use_sim_time': 'true',
                          'params_file': nav2_params,
                          'autostart': 'true',
                          'slam': 'false',
                          'use_composition': 'False'}.items(),
    )

    # ---------- ③ RViz2 ----------
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz',
        arguments=['-d', rviz_cfg], output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(PythonExpression(['not ', headless])),
    )

    # ---------- ④ 延时 8 s 再起 Nav2 ----------
    # Nav2 起来就要查 map→odom→base_link 的 TF。仿真还没跑起来（/clock 没走）
    # 时它查不到，会直接进入 "inactive" 并在日志里刷红字，
    # 虽然 lifecycle 重试能救回来，但学生看到一屏红字就慌了。延时最稳。
    nav2_delayed = TimerAction(period=8.0, actions=[nav2])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('map_file', default_value=default_map,
                              description='导航用的地图 yaml'),
        sim,
        rviz,
        nav2_delayed,
    ])
