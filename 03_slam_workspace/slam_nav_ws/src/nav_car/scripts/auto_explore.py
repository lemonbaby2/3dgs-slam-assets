#!/usr/bin/env python3
# =============================================================================
# auto_explore.py —— 自动巡场建图（无人值守时的"司机"）
# =============================================================================
# 真课堂上这一步是学生在 RViz 里点 [2D Goal Pose] 手动开的。
# 但我们要录视频、要复现、要在服务器上跑，就必须有个程序化的司机。
#
# 它做四件事：
#   1) 沿环形走廊的"中心线"走两圈 —— 起点是场地西南角，逆时针
#   2) 每 10 Hz 算一次"朝向目标的角误差"，输出 /cmd_vel（Twist）
#   3) 同时记录两条轨迹：
#         odom 轨迹 = 纯轮子积分（会漂）
#         map  轨迹 = slam_toolbox 修正后的位姿（有回环闭合）
#      两条轨迹画在同一张图上，就是"SLAM 到底修了什么"的最直接证据
#   4) 可选：把俯视相机 /birdview/image 每 3 帧存一张 .ppm，
#      事后用 ffmpeg 合成建图过程视频（不需要 cv2/PIL，纯标准库）
#
# 用法：
#   ros2 run nav_car auto_explore.py
#   ros2 run nav_car auto_explore.py --ros-args -p laps:=2 -p csv_out:=/tmp/t.csv
# =============================================================================
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener, LookupException, \
    ConnectivityException, ExtrapolationException

# 环形走廊中心线。中央块 5.6x3.6 偏心在 (0.8,0.5)，
# 于是把场地切成四条宽度不同的走廊（南 3.7 / 东 2.4 / 北 2.7 / 西 4.0 m），
# 中心线取每段的中点：
#   南 y=(-5 + -1.30)/2 = -3.15   东 x=(3.60 + 6)/2 = 4.80
#   北 y=( 2.30 + 5)/2 =  3.65    西 x=(-6 + -2.00)/2 = -4.00
# 顺序 = 逆时针：西南 → 东南 → 东北 → 西北 → 回到西南
WAYPOINTS = [(-4.00, -3.15), (4.80, -3.15), (4.80, 3.65), (-4.00, 3.65)]


class AutoExplore(Node):

    def __init__(self):
        super().__init__('auto_explore')

        # ---------- 参数 ----------
        self.declare_parameter('laps', 2)            # 跑几圈
        self.declare_parameter('speed', 0.50)        # 直线速度 m/s
        self.declare_parameter('goal_tol', 0.40)     # 离目标多近算到达 m
        self.declare_parameter('csv_out', '/tmp/explore_track.csv')
        self.declare_parameter('record_images', False)
        self.declare_parameter('image_dir', '/tmp/bird_frames')
        self.declare_parameter('image_stride', 3)    # 每 N 帧存一张
        # ★ 里程计原点是"车出生点"，不是世界原点。
        #   WAYPOINTS 写的是世界坐标（场地坐标系），所以要减掉出生点。
        #   不减的话：odom 原点是 (-4.5,-3.5)，程序却以为车在 (-4.5,-3.5) 的
        #   世界位置，于是第一个目标点在 odom 里变成 (-4.5,-3.5)，
        #   车会一头扎进西南墙角 —— 这个 bug 会让整张地图变成一朵扇子。
        self.declare_parameter('origin_x', -4.0)
        self.declare_parameter('origin_y', -3.15)

        self.laps = int(self.get_parameter('laps').value)
        self.speed = float(self.get_parameter('speed').value)
        self.goal_tol = float(self.get_parameter('goal_tol').value)
        self.csv_path = self.get_parameter('csv_out').value
        self.record_images = bool(self.get_parameter('record_images').value)
        self.image_dir = self.get_parameter('image_dir').value
        self.stride = int(self.get_parameter('image_stride').value)
        self.ox = float(self.get_parameter('origin_x').value)
        self.oy = float(self.get_parameter('origin_y').value)

        # ---------- 状态 ----------
        self.wp_i = 0                 # 当前目标点下标
        self.lap_i = 0                # 已完成的圈数
        self.done = False
        self.started = False          # 拿到第一帧 odom 才算开始
        self.odom = None              # 最新里程计位姿
        self.odom0 = None             # 出生点的 odom 位姿（用于坐标系对齐）
        self.map_pose = None          # 最新 map→base_link 位姿
        self.coverage = 0.0           # 已建图覆盖率 %
        self.n_img = 0
        self.t0 = None

        # ---------- QoS ----------
        # ★ 传感器类话题（/scan、/camera）在 ros_gz_bridge 里默认是 BEST_EFFORT。
        #   订阅端用默认的 RELIABLE 会"一个消息都收不到，且不报错"
        #   —— 这是第 7 章踩过的坑，这里显式写成 BEST_EFFORT。
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)

        # /map 是 latched（transient_local），要配套的 QoS 才收得到
        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = 1  # TRANSIENT_LOCAL

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        if self.record_images:
            self.create_subscription(Image, '/birdview/image',
                                     self.on_image, sensor_qos)

        # ---------- TF ----------
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)

        # ---------- 定时器 ----------
        self.timer = self.create_timer(0.1, self.tick)       # 10 Hz 控制
        self.stat_timer = self.create_timer(5.0, self.report)  # 5 s 打一次进度

        if self.record_images:
            os.makedirs(self.image_dir, exist_ok=True)
        self.csv = open(self.csv_path, 'w', encoding='utf-8')
        # 表头：时间 + 里程计位姿 + SLAM 位姿。两列并排，方便事后画图对比。
        self.csv.write('t,odom_x,odom_y,odom_yaw,map_x,map_y,map_yaw,wp,lap,cov\n')

        self.get_logger().info(
            f'自动巡场启动：{self.laps} 圈，速度 {self.speed} m/s，'
            f'轨迹写到 {self.csv_path}')

    # ------------------------------------------------------------------ 回调
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, yaw)
        self.started = True

    def on_map(self, msg: OccupancyGrid):
        # 覆盖率 = 已知格子（占用 100 或空闲 0）占全部格子的比例
        known = sum(1 for v in msg.data if v >= 0)
        total = max(1, len(msg.data))
        self.coverage = 100.0 * known / total

    def on_image(self, msg: Image):
        # 每 stride 帧存一张。纯标准库写 PPM（P6），ffmpeg 能直接吃。
        # 这样不依赖 cv2 / PIL —— DGX 上装这两个包常把 numpy 搞坏。
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        self.n_img += 1
        if self.n_img % self.stride:
            return
        w, h = msg.width, msg.height
        buf = bytes(msg.data).replace(b'\x00', b'\x00')  # 保持原样
        if msg.encoding == 'bgr8':
            # PPM 是 RGB，bgr8 要交换 R/B
            buf = bytearray(buf)
            buf[0::3], buf[2::3] = buf[2::3], buf[0::3]
        fn = os.path.join(self.image_dir, f'frame_{self.n_img // self.stride:05d}.ppm')
        with open(fn, 'wb') as f:
            f.write(b'P6\n%d %d\n255\n' % (w, h))
            f.write(bytes(buf))

    # ------------------------------------------------------------------ 控制
    def tick(self):
        if self.done or self.odom is None:
            return
        if self.t0 is None:
            self.t0 = self.get_clock().now().nanoseconds * 1e-9

        # 当前目标（世界坐标 → 里程计坐标）
        # 自校准：第一次拿到的 odom 位姿，就是车的出生点在世界里的位置
        # （本课出生点是 (-4.5,-3.5)）。用这个差值做偏移，
        # 不管 gz 的 odom 是从 0 开始还是直接用世界坐标，都能对上。
        x, y, yaw = self.odom
        if self.odom0 is None:
            # ★ 自校准只在"节点启动时车确实停在出生点"这一前提下成立。
            #   gz 差速插件发的 /odom 是从出生点算起的（出生瞬间读到 0,0），
            #   所以第一帧 odom 若明显偏离原点，说明节点是"中途接手"的 ——
            #   此时还把它当偏移量，每个目标点都会被整体平移这段距离。
            #   2026-12-01 实测：车停在西北角，首帧 odom=(0.24,6.80)，
            #   北侧航点被算成 y=13.60，车撞穿北墙开出场地，地图被污染成 379 格高。
            if math.hypot(x, y) > 0.60:
                self.get_logger().warn(
                    f'启动时车不在出生点 odom=({x:.2f},{y:.2f})，'
                    f'按"odom 从出生点算起"处理，偏移量置 0；'
                    f'否则目标点会被整体平移、车会开出场地')
                self.odom0 = (0.0, 0.0)
            else:
                self.odom0 = (x, y)
        wx, wy = WAYPOINTS[self.wp_i]
        gx = wx - self.ox + self.odom0[0]
        gy = wy - self.oy + self.odom0[1]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)

        # 到达判定：换下一个点，点表走完就 +1 圈
        if dist < self.goal_tol:
            self.wp_i += 1
            if self.wp_i >= len(WAYPOINTS):
                self.wp_i = 0
                self.lap_i += 1
                self.get_logger().info(
                    f'完成第 {self.lap_i} 圈，覆盖率 {self.coverage:.1f}%')
                if self.lap_i >= self.laps:
                    self.finish()
                    return

        # 把"到目标的向量"转到车体坐标系，得到角误差
        # atan2 结果在 (-pi, pi]，所以不用额外归一化。
        err = math.atan2(dy, dx) - yaw
        err = math.atan2(math.sin(err), math.cos(err))  # 归一化到 [-pi, pi]

        cmd = Twist()
        # 角速度：P 控制，2.0 rad/s 是"转 90° 约 0.8 s"的手感
        cmd.angular.z = max(-1.2, min(1.2, 2.0 * err))
        # 线速度：角误差大就减速（避免"边冲边拐"擦墙），最小留 0.12 m/s
        # 防止车彻底停死（停下来就再也转不动了）
        slow = max(0.25, 1.0 - abs(err) / 1.4)
        cmd.linear.x = self.speed * slow
        self.pub.publish(cmd)

        # ---------- 记录一条样本 ----------
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        self.lookup_slam_pose()
        mx, my, myaw = self.map_pose if self.map_pose else (float('nan'),) * 3
        self.csv.write(f'{t:.3f},{x:.4f},{y:.4f},{yaw:.4f},'
                       f'{mx:.4f},{my:.4f},{myaw:.4f},'
                       f'{self.wp_i},{self.lap_i},{self.coverage:.2f}\n')

    def lookup_slam_pose(self):
        # ★ 查 TF 必须 try/except 三类异常。启动头 1-2 秒 TF 还没建好，
        #   不捕获的话节点直接崩，学生看到的是"程序闪退"，查不到原因。
        try:
            tr = self.tf_buf.lookup_transform('map', 'base_link',
                                              rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return
        p = tr.transform.translation
        q = tr.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.map_pose = (p.x, p.y, yaw)

    def report(self):
        if self.done or self.odom is None:
            return
        self.get_logger().info(
            f'第 {self.lap_i + 1} 圈 / 目标点 {self.wp_i + 1}｜'
            f'覆盖率 {self.coverage:.1f}%｜'
            f'odom=({self.odom[0]:.2f},{self.odom[1]:.2f})')

    def finish(self):
        # 停车：发三帧零速度。只发一帧不够 —— 差速插件按最新一帧持续执行，
        # 但中间可能丢包，发三帧是最省事保险做法。
        self.done = True
        for _ in range(3):
            self.pub.publish(Twist())
        self.csv.flush()
        self.csv.close()
        self.get_logger().info(
            f'✅ 建图巡场完成：{self.laps} 圈，最终覆盖率 {self.coverage:.1f}%')
        self.get_logger().info('下一步：ros2 run nav2_map_server map_saver_cli -f nav_map')

        # ★★★ 关键：主动结束进程 ★★★
        # 之前这里只置 done=True 就返回，rclpy.spin(node) 永远不返回，
        # 进程一直挂着不退出。后果：
        #   · 写 shell 脚本时 `ros2 run nav_car auto_explore.py` 这一行会**永远阻塞**，
        #     后面的 map_saver_cli / 画图 / 导航全都执行不到（整个流程静默卡死，
        #     日志里看不到任何报错，最难查的一类 bug）。
        #   · 用 systemd-run 起长任务时，unit 也永远不会变 inactive。
        # 修法：给节点装一个"到点自杀"的定时器。
        #   finish() 之后留 1.5 秒把停车指令发完，然后 raise SystemExit。
        #   raise SystemExit 会被 main() 的 except 捕获 → 干净收尾。
        self.exit_timer = self.create_timer(1.5, self._shutdown_now)

    def _shutdown_now(self):
        """到点退出进程。"""
        self.get_logger().info('巡场结束，退出巡场司机进程')
        raise SystemExit


def main():
    rclpy.init()
    node = AutoExplore()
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
