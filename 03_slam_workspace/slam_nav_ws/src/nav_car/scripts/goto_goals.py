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
from tf2_ros import Buffer, TransformListener

# 三个目标点：**map 坐标系**（不是世界坐标！），沿走廊依次跑三段，
# 覆盖直行 + 两次 90° 转弯，把全局规划器（Smac）和局部控制器（DWB）都考到。
#
# ★★ 这三个坐标是从地图文件自动算出来的，换地图必须重算 ★★
#
# ★ 推荐做法：直接用配套脚本重算，别手填 ★
#     python3 scripts/map_goals.py --map ~/slam_nav_ws/src/nav_car/maps/nav_map.pgm --n 3
#   它会做连通域分析 + 距离变换，输出走廊中线上的目标点，
#   并自动避开"建图没覆盖到的边缘带"（在那些地方发目标点，Nav2 会报
#   "目标被拒绝（通常是越界或在地图外）"）。
#
# 手算的推导过程（讲课时可以在黑板上推）：
#   1) 场地：12×10 m 外墙，中央块 5.6×3.6 偏心在世界 (0.8, 0.5)
#   2) 四条走廊中线（世界坐标）：
#        南 y = (-5 + -1.30)/2 = -3.15
#        东 x = ( 3.60 + 6)/2 =  4.80
#        北 y = ( 2.30 + 5)/2 =   3.65
#        西 x = (-6 + -2.00)/2 = -4.00
#   3) 机器人出生点 = 世界 (-4.00, -3.15)，而 slam_toolbox 把
#      "出生那一刻的位姿"当成 map 原点 → 世界 (-4.0,-3.15) 就是 map (0,0)
#   4) 换算 map = 世界 - 出生点：
#        东走廊中线 x = 4.80 - (-4.00) = 8.80
#        南走廊中线 y = -3.15 - (-3.15) = 0.00
#        北走廊中线 y =  3.65 - (-3.15) = 6.80
#        西走廊中线 x = -4.00 - (-4.00) = 0.00
#   5) 得到下面三个目标点。
#
# ★ 填错的症状：目标点落在障碍里 → Nav2 报 status=6（ABORTED），
#   车在原地打转或干脆不动。判断方法：
#   把这个点画到 nav_map.pgm 上，看是不是在黑色墙体里。
GOALS = [(2.50, 0.80, 0.0),       # 出生点东北方向，路面中央
         (-0.60, 1.60, 1.2),     # 往北
         (1.60, 2.40, 2.4)]      # 东北     # 回到起点附近，朝东    # 西北角，朝西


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
        # ★ TF 缓冲：用来把 /odom 的位姿换算到 map 坐标系。
        #   /odom 是差速插件的里程计（odom 系），跟地图（map 系）不是一回事，
        #   直接把 odom 坐标画到地图上，车会偏出去一大截 —— 必须先查 TF。
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.csv = open(self.csv_path, 'w', encoding='utf-8')
        # 表头：x/y/yaw 是 **map 坐标系**，odom_x/odom_y 是原始里程计
        self.csv.write('t,x,y,yaw,goal,odom_x,odom_y,odom_yaw\n')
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
        """记录位姿。

        写两套坐标：
          x / y / yaw        —— map 坐标系（查 TF 得到），**画图用这套**
          odom_x / odom_y   —— 差速插件的原始里程计，用于对比"SLAM 修正了多少"

        ★ 为什么必须用 TF 换算：
          /odom 的原点是"车出生那一刻的位置"，而且会随打滑漂移；
          地图的原点是建图开始时的位姿。两者差一个固定偏移 + 一个漂移量。
          把 odom 坐标直接叠到地图上，车会明显偏离自己走过的路线。
        """
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        ox, oy, oyaw = self.odom

        mx, my, myaw = ox, oy, oyaw        # 查不到 TF 时的兜底（至少不崩）
        try:
            tr = self.tf_buf.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                rclpy.duration.Duration(seconds=0.2))
            mx = tr.transform.translation.x
            my = tr.transform.translation.y
            q = tr.transform.rotation
            myaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        except Exception:
            pass

        self.csv.write(f'{t:.3f},{mx:.4f},{my:.4f},{myaw:.4f},'
                       f'{self.cur_goal},{ox:.4f},{oy:.4f},{oyaw:.4f}\n')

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
