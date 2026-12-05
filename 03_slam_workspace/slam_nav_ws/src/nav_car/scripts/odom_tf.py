#!/usr/bin/env python3
# =============================================================================
# odom_tf.py —— 把 /odom 变成 TF：亲手发布 odom → base_link
# =============================================================================
# 为什么需要这个节点？（这是本课花了最久才定位的一个坑，值得单独讲）
#
# Gazebo 的差速插件本身会发 TF，但它是通过 gz 的 Pose_V 话题发的，
# 经过 ros_gz_bridge 转成 tf2_msgs/TFMessage 之后有两个副作用：
#   ① 时间戳粒度粗、偶发滞后 → slam_toolbox 按扫描时间戳查 TF 时抛
#      ExtrapolationException（"往未来外推"），那一帧被丢弃；
#   ② Pose_V 里可能同时带多个连杆的位姿，查询会挑到不相干的那条。
# 结果就是：车实际跑了 60 m，地图上的车纹丝不动，地图长成放射状的"扇子"。
#
# 正解：不问仿真器要 TF，直接在 ROS 侧用 /odom 消息（它自己是 50 Hz、
# 时间戳和 /scan 同源同钟）算出 odom → base_link，转发到 /tf。
# 这个节点只有几十行，但它是整条 TF 链的地基：
#
#     map ──(slam_toolbox)──> odom ──(本节点)──> base_link ──(URDF)──> laser_link
#
# ★★★ 本课最精妙的一个设计：TF 的时间戳取自 /scan，而不是 /odom ★★★
#
# 【为什么要这么做】
#
# slam_toolbox 的扫描匹配（scan matching）是这么取机器人位姿的：
#     lookupTransform(map, odom, TimePointZero)   ← 取"最新"的 TF
# 然后它**假设这个位姿正好对应刚收到的这一帧扫描**。
#
# 这个假设成立的前提是：**TF 的时间戳和扫描的时间戳必须一致**。
#
# 我们实测过（ts_probe.py，DGX 实测）：
#     odom 时间戳 - scan 时间戳：min -140 ms   max 620 ms   mean 17 ms
# 也就是说，**里程计的时间戳比激光帧平均早 17 ms、最多早 140 ms**。
#
# 错配 140 ms 意味着什么？
#     直行时：0.45 m/s × 0.14 s = 6.3 cm 的位置误差（还能忍）
#     转弯时：0.90 rad/s × 0.14 s = 0.126 rad = **7.2° 的角度误差**！
#
# 7.2° 足以让转角处的墙面被"扇形"地铺开 —— 这正是地图上那些
# 从一点发散的放射状条带的来源。**直线段看着准，转角处就散架。**
#
# 【本节点的做法】
#   订阅 /scan（10 Hz）和 /odom（50 Hz）：
#     · 每收到一帧 /scan，就用**它的 header.stamp** 作为 TF 的时间戳；
#     · 位姿取**最新收到的 /odom** 的位姿。
#   于是 TF 的时间戳 == 扫描的时间戳，位姿误差只剩
#   "最新 odom 相对这帧 scan 的滞后" ≈ odom 周期的一半 ≈ **≤20 ms**（50 Hz）。
#   转角角度误差从 7.2° 降到 ~1°，扇形拖影基本消除。
#
# ★ 为什么不用 odom 的时间戳？
#   因为 TF 的时间戳必须单调递增。如果用 odom 的时间戳，
#   而 odom 跑在 scan 前面（时间戳更早），那么
#   "最新 TF" 的时间戳会**落后于**当前 scan，
#   slam_toolbox 拿到的位姿就是"过去的位姿" —— 同样的错配，只是方向相反。
#
# ★ 为什么不用「当前时钟」？
#   TF 时间和 /scan 时间对不上，slam_toolbox 会丢帧，
#   症状是"车跑了、地图不动"，比扇形还糟。
#
# 【三个必须做对的点】
#   1) use_sim_time 必须是 true —— 仿真里用墙上时间会差出几十秒。
#   2) TF 时间戳必须单调递增 —— 这里靠 /scan 自身的递增性保证。
#   3) 位姿取最新 odom，不要外推 —— 20 ms 的滞后可以接受，
#      外推反而容易过冲。
# =============================================================================
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


class OdomTf(Node):

    def __init__(self):
        super().__init__('odom_tf')
        self.br = TransformBroadcaster(self)

        # 最新里程计位姿（缓存起来，等 scan 来了配对使用）
        self.latest_pose = None
        self.latest_stamp = None

        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)

        self.n = 0
        self.get_logger().info(
            'odom_tf 已启动：/odom -> TF(odom->base_link)，'
            'TF 时间戳取自 /scan（消除时序错配）')

    def on_odom(self, msg: Odometry):
        """只缓存，不发 TF。"""
        self.latest_pose = msg.pose.pose
        self.latest_stamp = msg.header.stamp

    def on_scan(self, msg: LaserScan):
        """每帧扫描发一版 TF，时间戳用扫描的。"""
        if self.latest_pose is None:
            return

        t = TransformStamped()
        # ★★★ 关键：时间戳取 /scan 的，不是 /odom 的 ★★★
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'          # 父：里程计原点
        t.child_frame_id = 'base_link'      # 子：车体

        p = self.latest_pose.position
        q = self.latest_pose.orientation
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = p.z
        t.transform.rotation = q

        self.br.sendTransform(t)

        self.n += 1
        if self.n % 200 == 0:
            self.get_logger().info(
                f'已转发 {self.n} 帧 TF，当前 ({p.x:.2f}, {p.y:.2f})')


def main():
    rclpy.init()
    node = OdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
