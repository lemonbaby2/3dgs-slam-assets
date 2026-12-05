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
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('nav_car')
    default_map = os.path.join(pkg, 'maps', 'nav_map.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'nav.rviz')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    map_file = LaunchConfiguration('map_file')
    # 初始位姿（车在 map 坐标系里的位置）—— 换地图后要改
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')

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
                          # ★★★ 这里的 'False' 必须首字母大写，写成 'false' 会炸！★★★
                          #
                          # Nav2 Jazzy 的 bringup_launch.py 内部是这么写的：
                          #     slam = LaunchConfiguration('slam')
                          #     use_localization = LaunchConfiguration('use_localization')
                          #     ...
                          #     condition=IfCondition(PythonExpression(['not ', slam, ' and ',
                          #                                                     use_localization])),
                          #
                          # PythonExpression 内部是 **eval(expr)**，不是字符串比较！
                          # 所以：
                          #     传 'False' → eval("not False and False") → 合法 → False
                          #     传 'false' → eval("not false and false") → **NameError**
                          #
                          # 现象：launch 一启动就抛
                          #     [ERROR] [launch]: Caught exception in launch:
                          #            name 'false' is not defined
                          # 然后整条 launch 链崩掉，Nav2 根本起不来，
                          # 但错误信息里**完全看不出是哪个参数写错了** ——
                          # 这是 Nav2 最坑的一个参数，课件里必须点名。
                          #
                          # 同理 'use_localization' 也要用大写的 Python 字面量。
                          #
                          # ★★ 但 use_localization 的值必须是 'True'（不是 'False'）★★
                          # Nav2 Jazzy bringup_launch.py 的两个分支：
                          #     condition=IfCondition(PythonExpression([slam, ' and ',
                          #                                         use_localization])),      # → slam_launch.py
                          #     condition=IfCondition(PythonExpression(['not ', slam, ' and ',
                          #                                         use_localization])),      # → localization_launch.py
                          #
                          # 只有 localization 分支里才有 **map_server + amcl**，
                          # 而它们是"map 坐标系"的唯一来源。
                          # 所以：
                          #     slam=False, use_localization=True  → 起 map_server + AMCL ✅ 导航模式
                          #     slam=True,  use_localization=True  → 起 slam_toolbox     ❌ 和 AMCL 抢 map→odom
                          #     slam=False, use_localization=False → 两个都不起 ❌
                          #        现象：planner_server 刷
                          #          "Invalid frame ID \"map\" passed to canTransform"
                          #          因为整个 TF 树里根本没有 map 这个坐标系
                          'slam': 'False',
                          'use_localization': 'True',
                          'use_composition': 'False'}.items(),
    )

    # ---------- ③ RViz2 ----------
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz',
        arguments=['-d', rviz_cfg], output='screen',
        parameters=[{'use_sim_time': True}],
        # LaunchConfiguration 传进来是字符串 "true"/"false"，
        # 直接写 PythonExpression(['not ', headless]) 会拼成 `not true` → 报
        # "name 'true' is not defined"。必须比较字符串。
        condition=IfCondition(
            PythonExpression(['"', headless, '" != "true"'])),
    )

    # ---------- ③.5 发初始位姿给 AMCL ----------
    # ★ 这是让整条导航链跑通的关键一步，缺了它 AMCL 永远不会发 map→odom，
    #   然后 planner_server 卡在 inactive，日志里全是"TF 不存在"，
    #   但真正的原因只是"没人告诉 AMCL 车在地图里的位置"。
    #   （详见 scripts/set_initial_pose.py 的注释）
    #
    # 延时 12 秒：等 Nav2 的 AMCL 完成 configure+activate 并订阅上 /initialpose。
    # 脚本本身还会每 1 秒重发一次直到 map→odom 出现，所以时序宽松一点也没关系。
    init_pose = Node(
        package='nav_car', executable='set_initial_pose.py',
        name='set_initial_pose', output='screen',
        parameters=[{'use_sim_time': True},
                    # ★ LaunchConfiguration 传过来一定是**字符串**（"0.0"），
                    #   而 declare_parameter('x', 0.0) 声明的是 double，
                    #   类型对不上 rclpy 会直接拒绝（Invalid parameter type）。
                    #   所以要用 ParameterValue 显式指定类型。
                    #
                    # ★★ ParameterValue 的 value_type 要的是 **Python 类型**，
                    #    不是 rcl_interfaces 的 ParameterType 枚举！★★
                    #    写错会报：
                    #      ValueError: Unrecognized data type: 3
                    #    （3 正好是 ParameterType.PARAMETER_DOUBLE 的数值，
                    #      所以看起来很"合理"，但 launch 只认 float/int/bool/str）
                    {'x': ParameterValue(initial_x, value_type=float)},
                    {'y': ParameterValue(initial_y, value_type=float)},
                    {'yaw': ParameterValue(initial_yaw, value_type=float)},
                    {'timeout': 60.0}],
    )
    # ★★★ 时序是关键：这里必须是 6 秒，不能是 12 秒！★★★
    #
    # 原因是一个"鸡生蛋"的死锁：
    #   · AMCL 没收到初始位姿 → 不发 map→odom → global_costmap 查不到
    #     base_link→map → planner_server 激活失败（Nav2 内部会 abort）
    #   · planner_server 一 abort，**整个 launch 链就崩了**，
    #     所有进程收到 SIGINT 被杀掉
    #   · 如果初始位姿脚本排在 Nav2 之后（哪怕只晚 4 秒），
    #     它还没来得及发第一帧，launch 就已经崩了 —— 死锁，无解
    #
    # 所以正确顺序是：
    #   +6s  set_initial_pose 启动（早于 Nav2），开始每 1 秒重发 /initialpose
    #   +9s  Nav2 启动 → AMCL configure/activate，订阅上 /initialpose
    #   +10s AMCL 收到初始位姿 → 发出 map→odom
    #   +11s planner_server 激活 → base_link→map 查得到 → 成功
    #
    # 脚本会一直重发直到检测到 map→odom 出现才退出，
    # 所以早启动几秒发出去的"无效帧"不会造成任何影响。
    init_pose_delayed = TimerAction(period=6.0, actions=[init_pose])

    # ---------- ④ 延时 8 s 再起 Nav2 ----------
    # Nav2 起来就要查 map→odom→base_link 的 TF。仿真还没跑起来（/clock 没走）
    # 时它查不到，会直接进入 "inactive" 并在日志里刷红字，
    # 虽然 lifecycle 重试能救回来，但学生看到一屏红字就慌了。延时最稳。
    # 延时 10 秒：比 set_initial_pose（6 秒）晚 4 秒，
    # 保证 AMCL 起来时已经有 /initialpose 在发了。
    nav2_delayed = TimerAction(period=10.0, actions=[nav2])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('map_file', default_value=default_map,
                              description='导航用的地图 yaml'),
        DeclareLaunchArgument('initial_x', default_value='0.0',
                              description='初始位姿 x（map 坐标系，米）'),
        DeclareLaunchArgument('initial_y', default_value='0.0',
                              description='初始位姿 y（map 坐标系，米）'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0',
                              description='初始位姿 yaw（map 坐标系，弧度）'),
        sim,
        rviz,
        nav2_delayed,
        init_pose_delayed,
    ])
