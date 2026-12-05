#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
set_initial_pose.py —— 给 AMCL 发初始位姿，让 map→odom 这段 TF 出现
================================================================================
【为什么必须有这个脚本】

Nav2 的 AMCL 是**基于定位的**：它要先知道"机器人在地图里的位置"，
才能开始粒子滤波。启动时这个位置是未知的，所以 AMCL 会一直等，
并且刷这条警告：

    [amcl]: AMCL cannot publish a pose or update the transform.
            Please set the initial pose...

而此时 map→odom 这段 TF 根本不存在，于是连锁反应：

    AMCL 不发 map→odom
        → global_costmap 查 base_link→map 查不到
        → 报 "Failed to activate global_costmap because transform
            from base_link to map did not become available"
        → planner_server 卡在 inactive
        → lifecycle_manager 报 "Failed to bring up all requested nodes"
        → bt_navigator 也起不来
        → 整个导航栈瘫痪

**现象极具误导性**：所有错误都指向"TF 断了""坐标系不存在"，
但根因只是"没人给 AMCL 报个初始位置"。这是第 8 章最容易卡死的一步。

【两种解法，本包两种都用】

① 命令行手动发一次（课堂现场演示用，看得见原理）：
       ros2 topic pub --once /initialpose \
         geometry_msgs/msg/PoseWithCovarianceStamped \
         "{header: {frame_id: map}, \
           pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, \
                        orientation: {w: 1.0}}, \
                 covariance: [0.25,0.0,0.0,0.0, 0.0,0.25,0.0,0.0, \
                             0.0,0.0,0.0,0.0, 0.0,0.0,0.0,0.068, \
                             0.0,0.0,0.0,0.0, 0.0,0.0,0.0,0.0, \
                             0.0,0.0,0.0,0.0, 0.0,0.0,0.0,0.0, \
                             0.0,0.0,0.0,0.0, 0.0,0.0,0.0,0.0, \
                             0.0,0.0,0.0,0.0]}}"

② 本脚本自动发（推荐，launch 里已经挂上了）：
   它每 1 秒发一次，直到检测到 map→odom 这段 TF 真的出现了才退出。
   为什么"反复发"而不是"发一次"？
     因为 AMCL 刚 activate 时订阅还没建好，第一个 initialpose 可能被丢掉。
     重复发几遍，AMCL 一定收得到。

【初始位姿该填多少】

填**车在地图里的位置**（map 坐标系）。
本课的建图和导航用的是同一个出生点（世界坐标 -4.0, -3.15），
而建图时 slam_toolbox 把"机器人出生那一刻的位姿"当作地图原点，
所以车在地图里就在 (0, 0) 附近 → 初始位姿填 (0, 0, 0) 即可。

★ 换了地图就要改这里：把 x/y 改成车在新地图里的位置。
   填错的后果：AMCL 会从错误的位置开始搜，
   粒子都收敛不到真实位置，表现为"车在原地转圈找不到路"。
"""
import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from tf2_ros import Buffer, TransformListener


class SetInitialPose(Node):

    def __init__(self):
        super().__init__('set_initial_pose')

        # ---- 参数 ----
        # ★ rclpy 的 declare_parameter 第三个参数必须是 **ParameterDescriptor 对象**，
        #   不是字符串！写错会报：
        #     TypeError: Third element 初始位姿 x（map 坐标系） at index 0
        #                in parameters list is not a ParameterDescriptor.
        #   这个报错信息完全不指向"你把描述写成了字符串"，很难查。
        #   正确写法：from rcl_interfaces.msg import ParameterDescriptor
        #             declare_parameter('x', 0.0, ParameterDescriptor(description='...'))
        self.declare_parameter('x', 0.0, ParameterDescriptor(
            description='初始位姿 x（map 坐标系，米）'))
        self.declare_parameter('y', 0.0, ParameterDescriptor(
            description='初始位姿 y（map 坐标系，米）'))
        self.declare_parameter('yaw', 0.0, ParameterDescriptor(
            description='初始位姿 yaw（map 坐标系，弧度）'))
        self.declare_parameter('timeout', 60.0, ParameterDescriptor(
            description='等 map→odom 出现的最长时间（秒）'))
        self.declare_parameter('retry_period', 1.0, ParameterDescriptor(
            description='重发间隔（秒）'))

        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.yaw = float(self.get_parameter('yaw').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.retry = float(self.get_parameter('retry_period').value)

        # ★ QoS 必须用 transient_local + reliable？
        #   /initialpose 是**一次性**话题，AMCL 用普通 QoS 订阅即可。
        #   但为了保证"AMCL 晚启动也能收到"，这里用 RELIABLE + KEEP_LAST(1)。
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(PoseWithCovarianceStamped,
                                          '/initialpose', qos)

        # TF 缓冲：用来确认 map→odom 真的出现了
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)

        self.sent = 0
        self.get_logger().info(
            f'准备发送初始位姿 (x={self.x:.2f}, y={self.y:.2f}, yaw={self.yaw:.2f}) '
            f'到 map 坐标系')

        self.timer = self.create_timer(self.retry, self.tick)

    def build_msg(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()

        p = msg.pose.pose.position
        p.x = self.x
        p.y = self.y
        p.z = 0.0

        q = msg.pose.pose.orientation
        q.z = math.sin(self.yaw / 2.0)
        q.w = math.cos(self.yaw / 2.0)

        # 协方差矩阵（6×6，行优先展开成 36 个数）
        # ★ 数值含义：x/y 方向初始不确定度 0.25 m²（标准差 0.5 m），
        #   yaw 方向 0.068 rad²（标准差 0.26 rad）。
        #   给太大 → AMCL 认为"我不知道车在哪"，搜索范围大、收敛慢；
        #   给太小 → 粒子全被剪掉，AMCL 直接丢定位。
        #   0.25 / 0.068 是 Nav2 默认值，也是最保险的起点。
        cov = [0.0] * 36
        cov[0] = 0.25    # xx
        cov[7] = 0.25    # yy
        cov[14] = 0.0
        cov[21] = 0.0
        cov[28] = 0.0
        cov[35] = 0.068  # yaw yaw
        msg.pose.covariance = cov
        return msg

    def map_to_odom_ready(self):
        """map→odom 这段 TF 出现了吗？"""
        try:
            self.tf_buf.lookup_transform('map', 'odom', rclpy.time.Time())
            return True
        except Exception:
            return False

    def tick(self):
        # 已经有 TF 了 → 收工退出（否则这个节点会一直占着进程）
        if self.map_to_odom_ready():
            self.get_logger().info(
                f'✅ map→odom 已建立（共发送 {self.sent} 次初始位姿），定位就绪')
            raise SystemExit

        self.pub.publish(self.build_msg())
        self.sent += 1
        if self.sent == 1:
            self.get_logger().info('  已发送第 1 次 /initialpose，继续等待 AMCL 接收…')
        elif self.sent % 5 == 0:
            self.get_logger().info(f'  已发送 {self.sent} 次，AMCL 还没建立 map→odom')


def main():
    rclpy.init()
    node = SetInitialPose()
    start = node.get_clock().now()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            # 超时保护：不至于无限挂着
            el = (node.get_clock().now() - start).nanoseconds / 1e9
            if el > node.timeout:
                node.get_logger().warn(
                    f'等了 {el:.0f} 秒还没建立 map→odom。\n'
                    '  查这三条：\n'
                    '   1) ros2 lifecycle get /amcl  → 必须是 active [3]\n'
                    '   2) ros2 topic hz /scan       → 激光要有数据\n'
                    '   3) ros2 run tf2_ros tf2_echo odom base_link → 要有输出\n'
                    '  都正常但还是不行，多半是初始位姿填错了：'
                    '它必须是车在 map 坐标系里的位置，不是世界坐标。')
                break
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main() or 0)
