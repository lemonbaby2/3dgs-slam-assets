#!/usr/bin/env python3
# =============================================================================
# build_map.launch.py —— 第 8 章 8.4.2 节：一条命令拉起「仿真 + 建图」
# =============================================================================
# 对应书圈第 8 章 PPT 里 build_map.launch.py 的十个动作（PPT 第 57-58 页）：
#   (1) 取世界文件路径         (6) 桥接图像
#   (2) 读机器人 SDF 字符串     (7) 发布机器人状态
#   (3) Gazebo 加载世界         (8) 启动 RViz2
#   (4) 把机器人加进世界         (9) 启动 slam_toolbox 实时建图
#   (5) 桥接里程计/关节/速度     (10) 启动导航系统
#
# 本包的实现顺序略有调整：把 (10) Nav2 拿掉，只留 slam_toolbox。
# 原因是"边建图边导航"要 Nav2 已经跑起来，而 Nav2 需要一张地图参数；
# 第一节课先纯建图，把 map→odom→base_link 这条 TF 链讲清楚，
# 导航放 04_navigate.sh（对应 PPT 8.7 节）单独做，学生不容易晕。
#
# 用法：
#   ros2 launch nav_car build_map.launch.py                      # 有桌面：开 Gazebo 窗口 + RViz
#   ros2 launch nav_car build_map.launch.py headless:=true       # 服务器：只开仿真服务
#   ros2 launch nav_car build_map.launch.py use_rviz:=false      # 不想开 RViz（省内存）
# =============================================================================
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # ---------- 所有"路径"先算出来，后面不再拼接字符串 ----------
    pkg = get_package_share_directory('nav_car')
    world_file = os.path.join(pkg, 'worlds', 'nav_world.sdf')
    model_sdf = os.path.join(pkg, 'models', 'nav_car', 'model.sdf')
    urdf_file = os.path.join(pkg, 'urdf', 'nav_car.urdf')
    bridge_cfg = os.path.join(pkg, 'config', 'nav_bridge.yaml')
    slam_cfg = os.path.join(pkg, 'config', 'slam_params.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'nav.rviz')

    # ---------- 启动参数 ----------
    # headless 默认 false：有桌面的学生直接看到窗口；
    # 在 DGX / 无显示器的机器上必须传 true，否则 gz sim 会去连 X 并崩溃。
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    autostart_drive = LaunchConfiguration('autostart_drive')
    use_slam = LaunchConfiguration('use_slam')

    # ---------- (2) 读机器人 SDF 到字符串 ----------
    # ★ 为什么不用 ros_gz_sim create -file？
    #   -file 走的是"URDF/SDF 文件解析"，只把几何和关节搬进仿真，
    #   <plugin>（差速驱动、传感器）会被丢掉 —— 车会掉下来但永远不会动，
    #   而且不报错。所以必须把 model.sdf 原文当字符串塞进去，
    #   插件才会跟着一起加载。这是本课第一个"静默失败"。
    with open(model_sdf, 'r', encoding='utf-8') as f:
        robot_sdf_str = f.read()

    # ---------- (1)(3) 启动 Gazebo ----------
    # -r 立刻开始仿真（不加就是暂停状态，车不动）
    # -s 只跑服务端（无 GUI）
    # --headless-rendering 用 EGL 离屏渲染 —— 服务器上跑相机/激光的必要参数
    #
    # ★ 这里写成"两份 IncludeLaunchDescription + 互斥 condition"，而不是在
    #   python 里 if 判断。原因：launch 参数是**运行时**才确定的值
    #   （LaunchConfiguration 是 Substitution，不是 str），
    #   在 generate_launch_description() 里 if 它是拿不到真值的
    #   —— 常见错误是 headless:=true 传了但没生效，gz sim 仍去连 X 然后崩。
    gz_launch = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('ros_gz_sim'),
                     'launch', 'gz_sim.launch.py'))

    gz_sim = IncludeLaunchDescription(
        gz_launch,
        launch_arguments={
            'gz_args': f'-r -s --headless-rendering {world_file}'}.items(),
        condition=IfCondition(headless),
    )
    gz_sim_gui = IncludeLaunchDescription(
        gz_launch,
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
        condition=IfCondition(PythonExpression(['not ', headless])),
    )

    # ---------- (4) 把机器人放进世界 ----------
    # -z 0.02：让轮子略高于地面自然落下；写 0 会让轮子陷进地面，
    #          差速插件第一步就算出巨大的接触冲量，车会"弹"一下。
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-string', robot_sdf_str,
                   '-name', 'nav_car',
                   '-x', '-4.5', '-y', '-3.5', '-z', '0.02',
                   '-Y', '0.0'],
    )

    # ---------- (5)(6) 话题桥接 ----------
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='gz_bridge', output='screen',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
    )

    # ---------- (7) 机器人状态发布（TF 树）----------
    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_desc = f.read()
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
    )

    # ---------- (8) RViz2 ----------
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz',
        arguments=['-d', rviz_cfg], output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    # ---------- (9) slam_toolbox ----------
    # ★ 必须用 online_async_launch.py 这个官方 launch，不能自己 Node 起
    #   slam_toolbox 可执行文件。原因：slam_toolbox 是**生命周期节点**，
    #   刚起来是 unconfigured，不 configure+activate 就永远不处理扫描。
    #   官方 launch 里带了一个 lifecycle 管理节点，帮你自动激活。
    #   自己起 Node 的典型现象：节点在、/scan 有数据、/map 一个发布者都没有。
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': slam_cfg,
                          'use_sim_time': 'true'}.items(),
        # ★ use_slam:=false 时不起 slam_toolbox。
        #   做 Nav2 导航必须关掉它：slam_toolbox 和 AMCL 都会发 map→odom，
        #   两个发布者抢同一个 TF，RViz 里地图会疯狂闪、Nav2 直接报
        #   "Timed out waiting for transform"，是第 8 章最难查的冲突。
        condition=IfCondition(use_slam),
    )

    # ---------- 自动巡场（可关）----------
    # 建图需要有人开车。真课堂让学生用 RViz 的 [2D Goal Pose] 手动开；
    # 无人值守时用这个脚本按环形走廊跑两圈，保证地图是闭环的。
    # 延时 8 s：等 Gazebo 起来、TF 树建好、slam_toolbox 激活完再发速度。
    drive = TimerAction(
        period=8.0,
        actions=[Node(
            package='nav_car', executable='auto_explore.py',
            name='auto_explore', output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(autostart_drive),
        )],
    )

    return LaunchDescription([
        # 把包里的 models 目录加进资源路径，学生才能用 model://nav_car
        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.join(pkg, 'models')),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true=只开仿真服务（服务器/无桌面）'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='是否启动 RViz2'),
        DeclareLaunchArgument('autostart_drive', default_value='true',
                              description='是否自动巡场建图'),
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='false=不启动 slam_toolbox（导航模式用）'),
        gz_sim,          # headless 分支
        gz_sim_gui,      # GUI 分支（与上面互斥）
        spawn,
        bridge,
        rsp,
        rviz,
        slam,
        drive,
    ])
