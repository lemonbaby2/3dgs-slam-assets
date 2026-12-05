#!/usr/bin/env python3
# =============================================================================
# goto_goals.py —— 第 8 章 8.7 节：用 Nav2 的 Action 接口发目标点
# =============================================================================
# 为什么不用 `ros2 action send_goal` 一行命令？
#   那一行只发一个点、只打印结果。我们要的是"连续走三个点 + 记录实际轨迹"，
#   用来出「规划路径 vs 实际轨迹」那张对比图。
#
# 这个脚本演示了 Nav2 最核心的三件事（PPT 8.2.1 动作服务器那一节）：
#   1) 导航是**动作**，不是服务：能收到持续 feedback（剩余距离），
#      最后才给一个 result（成功/失败）
#   2) 目标点在 map 坐标系里给，姿态用四元数（这里只用 yaw 构造）
#   3) 客户端可以随时 cancel —— 这正是动作比服务适合导航的原因
#
# 用法：
#   ros2 run nav_car goto_goals.py
#   ros2 run nav_car goto_goals.py --ros-args -p csv_out:=/tmp/nav_track.csv
# =============================================================================
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import Image

# 三个目标点：走廊上依次跑三段，覆盖直行 + 两次 90° 转弯
# 这样"规划器（全局 A*/Smac）"和"控制器（DWB）"都能被考到
GOALS = [(4.5, -3.5, 0.0),      # 东侧走廊，朝东
         (4.5, 3.5, 1.5708),    # 东北角，朝北
         (-4.5, 3.5, 3.1416)]   # 西北角，朝西


class GotoGoals(Node):

    def __init__(self):
        super().__init__('goto_goals')
        self.declare_parameter('csv_out', '/tmp/nav_track.csv')
        self.csv_path = self.get_parameter('csv_out').value

        self.cli = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)

        self.odom = (0.0, 0.0, 0.0)
        self.plan = []          # 全局规划路径（map 坐标系）
        self.cur_goal = 0
        self.csv = open(self.csv_path, 'w', encoding='utf-8')
        self.csv.write('t,x,y,yaw,goal\n')
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(0.2, self.log_pose)

        self.get_logger().info('等待 navigate_to_pose 动作服务器...')
        self.cli.wait_for_server()
        self.get_logger().info('✅ Nav2 就绪，开始依次发送目标点')
        self.send_next()

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, yaw)

    def on_plan(self, msg: Path):
        # /plan 是规划器每算一次就发一次的全局路径，存最后一版用于画图
        self.plan = [(ps.pose.position.x, ps.pose.position.y)
                     for ps in msg.poses]

    def log_pose(self):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        x, y, yaw = self.odom
        self.csv.write(f'{t:.3f},{x:.4f},{y:.4f},{yaw:.4f},{self.cur_goal}\n')

    def send_next(self):
        if self.cur_goal >= len(GOALS):
            self.csv.flush()
            self.csv.close()
            # 把规划路径落到文件，供画图脚本使用
            with open(self.csv_path + '.plan', 'w', encoding='utf-8') as f:
                f.write('x,y\n')
                for px, py in self.plan:
                    f.write(f'{px:.4f},{py:.4f}\n')
            self.get_logger().info('✅ 所有目标点完成')
            raise SystemExit

        gx, gy, gyaw = GOALS[self.cur_goal]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'      # ★ 必须是 map，不是 odom
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        # 四元数只绕 z 转：z=sin(yaw/2), w=cos(yaw/2)
        goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)

        self.get_logger().info(
            f'→ 目标 {self.cur_goal + 1}/{len(GOALS)}: ({gx}, {gy}) yaw={gyaw}')
        fut = self.cli.send_goal_async(goal, feedback_callback=self.on_fb)
        fut.add_done_callback(self.on_goal_accepted)

    def on_goal_accepted(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error('目标被拒绝（通常是越界或在地图外）')
            self.cur_goal += 1
            self.send_next()
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_fb(self, fb):
        # feedback 里有 distance_remaining / navigation_time：
        # 正是"动作服务器能持续汇报进度"的最好证明
        d = fb.feedback.distance_remaining
        self.get_logger().info(f'   剩余 {d:.2f} m', throttle_duration_sec=2.0)

    def on_result(self, fut):
        status = fut.result().status
        # 4 = STATUS_SUCCEEDED（action_msgs/msg/GoalStatus）
        ok = (status == 4)
        self.get_logger().info(f'结果: {"成功" if ok else f"失败(status={status})"}')
        self.cur_goal += 1
        self.send_next()


def main():
    rclpy.init()
    node = GotoGoals()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
