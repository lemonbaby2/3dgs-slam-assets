#!/usr/bin/env python3
# =============================================================================
# astar_planner.py —— 第 8 章 8.6 节：路径规划 + A*
# =============================================================================
# 这个节点的唯一职责：**在 /map 这张占据栅格上，用 A* 算出一条从车到目标点的路径**。
#
# 为什么不用 Nav2 的 planner_server？
#   Nav2 的 Smac/NavFn 是"产品级"实现：套了 behavior tree、lifecycle、costmap 三层，
#   学生点开 costmap 只看到一堆膨胀，看不到"搜索"这件事本身。
#   8.6 节要讲的是 **算法**：open set / closed set / f=g+h / 启发函数怎么剪枝。
#   所以这里用 100 行 Python 把 A* 摊开写，每一次扩展都画出来 —— 
#   学生能亲眼看见"波前"从起点一圈圈扩到终点，这才是 8.6 该有的画面。
#
# 订阅：
#   /map        (nav_msgs/OccupancyGrid, transient_local)   —— 建图结果或 slam_toolbox 实时输出
#   /goal_pose  (geometry_msgs/PoseStamped)                 —— RViz 里点 [2D Goal Pose] 就是它
# 发布：
#   /plan       (nav_msgs/Path)         —— 标准全局路径话题（Nav2/RViz 都能直接显示）
#   /astar_viz  (visualization_msgs/MarkerArray)
#       ① 搜索过程热力图（按扩展顺序染色：早=蓝 晚=红，能看出波前方向）
#       ② 最终路径（亮绿色折线）
#       ③ 起点（蓝球）/ 终点（红球）
#       ④ 指标文字牌（路径长度 / 扩展节点数 / 耗时）—— 讲"算法效率"时有据可依
#
# 用法：
#   ros2 run nav_car astar_planner.py
#   ros2 run nav_car astar_planner.py --ros-args -p goal_x:=4.0 -p goal_y:=3.0
#   ros2 run nav_car astar_planner.py --ros-args -p robot_radius:=0.30 -p allow_unknown:=true
# =============================================================================
import heapq
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


class AStarPlanner(Node):
    def __init__(self):
        super().__init__('astar_planner')

        # ---------- 参数 ----------
        # 机器人等效半径：用于"障碍膨胀"。车实际 0.30×0.22 m，
        # 取内切半径 0.22 而不是外接 0.36，否则窄门直接判死。
        self.declare_parameter('robot_radius', 0.22)
        # 占据判定阈值：OccupancyGrid 里 >= 该值算障碍
        # （slam_toolbox 输出 0~100，内墙实测 85~100，噪点 60 左右 → 取 65 稳）
        self.declare_parameter('occ_threshold', 65)
        # 未知区域是否可通行。false = 当墙（保守，地图没画到的地方不去）
        self.declare_parameter('allow_unknown', False)
        # 起点/终点被膨胀层盖住时，允许向外找空位的最远距离（米）
        self.declare_parameter('snap_radius', 1.0)
        # 启动即规划一次（脚本化演示用，免得每次都要手点）
        self.declare_parameter('goal_x', float('nan'))
        self.declare_parameter('goal_y', float('nan'))
        # 只在同一个格子上重新规划（避免每次重发都重算）
        self.declare_parameter('republish_hz', 2.0)
        # 是否在 3D 场景里挂指标文字牌。
        # ★ 默认关：RViz 的 3D 文字层用 OGRE 字体，**没有中文字形**，
        #   而且长句会跨出渲染面板被裁掉。指标更适合写在讲稿/PPT 里。
        self.declare_parameter('show_metrics', False)

        self.r = float(self.get_parameter('robot_radius').value)
        self.occ_thr = int(self.get_parameter('occ_threshold').value)
        self.allow_unknown = bool(self.get_parameter('allow_unknown').value)
        self.snap = float(self.get_parameter('snap_radius').value)
        self.show_metrics = bool(self.get_parameter('show_metrics').value)

        # ---------- QoS ----------
        # /map 必须 transient_local：slam_toolbox/map_server 是"一发布就锁存"，
        # 晚加入的订阅者（比如这个节点后启动）用 VOLATILE 会永远收不到地图，
        # 表现是"节点起来了但一直说没地图"。
        map_qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)

        self.grid = None          # OccupancyGrid 消息
        self.free = None          # bool 数组，True = 可走
        self.inflated = None      # 障碍膨胀后的 bool 数组，True = 障碍
        self.path_msg = None      # 最近一次的 Path
        self.viz_msg = None       # 最近一次的 MarkerArray
        self.stats = None

        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)

        self.path_pub = self.create_publisher(Path, '/plan', 10)
        self.viz_pub = self.create_publisher(MarkerArray, '/astar_viz', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 复发布：RViz 的 Path/Marker 显示是 volatile，节点只发一次的话
        # RViz 后开或刷新就看不到 → 定时重发，纯"显示层"行为，不重算。
        hz = max(0.2, float(self.get_parameter('republish_hz').value))
        self.create_timer(1.0 / hz, self.republish)

        gx = float(self.get_parameter('goal_x').value)
        gy = float(self.get_parameter('goal_y').value)
        self.pending_goal = None if (math.isnan(gx) or math.isnan(gy)) else (gx, gy)

        self.create_timer(1.0, self.try_startup_goal)
        self.get_logger().info(
            f'A* 规划器就绪  r={self.r:.2f}m  occ>={self.occ_thr}  '
            f'未知可通行={self.allow_unknown}')
        self.get_logger().info('在 RViz 里点 [2D Goal Pose] 发目标点，或发布 /goal_pose')

    # ------------------------------------------------------------------ 地图
    def on_map(self, msg):
        """收到新地图 → 转成 numpy → 做膨胀预处理（A* 每步只查表，不再算膨胀）"""
        if self.grid is not None and \
                msg.info.width == self.grid.info.width and \
                msg.info.height == self.grid.info.height and \
                abs(msg.info.resolution - self.grid.info.resolution) < 1e-9:
            # 尺寸没变：只刷新占用值，省掉膨胀（slam_toolbox 每 2s 刷一次会发很多）
            self.grid = msg
            self._rebuild_free()
            return
        self.grid = msg
        self._rebuild_free()
        self.get_logger().info(
            f'地图更新 {msg.info.width}×{msg.info.height} @ {msg.info.resolution:.3f} m/格 '
            f'原点({msg.info.origin.position.x:.2f}, {msg.info.origin.position.y:.2f})')

    def _rebuild_free(self):
        w, h = self.grid.info.width, self.grid.info.height
        data = np.asarray(self.grid.data, dtype=np.int16).reshape(h, w)
        # ROS 的 OccupancyGrid 是"行优先、从 origin 的左下角往上"，
        # 但数组第 0 行对应 y=0 → 用 [iy, ix] 索引时不需要翻转，
        # 只是画图/取点时 y 越大索引越大，和笛卡尔 y 同向，天生一致。
        blocked = data >= self.occ_thr
        if not self.allow_unknown:
            blocked |= (data < 0)          # 未知当墙
        self.blocked_raw = blocked
        self.free = ~blocked
        self.inflated = self._inflate(blocked)

    def _inflate(self, blocked):
        """把障碍按机器人半径膨胀，得到"可通行掩码"。

        为什么必须膨胀：A* 把车当质点，贴墙 1 cm 的路径它是会走的，
        真车 30 cm 宽，贴这么近必撞。膨胀等于"把车缩成点、把墙长胖"，
        这是所有栅格规划器的通用做法（Nav2 的 inflation_layer 同一个思路）。
        """
        res = self.grid.info.resolution
        cells = int(math.ceil(self.r / res))
        if cells <= 0:
            return blocked.copy()
        out = blocked.copy()
        # 用圆的二值模板逐层膨胀（不需要 scipy，够快：半径 4~5 格）
        for dy in range(-cells, cells + 1):
            for dx in range(-cells, cells + 1):
                if dx * dx + dy * dy > cells * cells:
                    continue
                if dx == 0 and dy == 0:
                    continue
                # np.roll 会把边缘绕回，用切片手写更安全
                src = blocked[max(0, -dy):blocked.shape[0] - max(0, dy),
                              max(0, -dx):blocked.shape[1] - max(0, dx)]
                dst = out[max(0, dy):out.shape[0] - max(0, -dy),
                          max(0, dx):out.shape[1] - max(0, -dx)]
                dst |= src
        return out

    # ------------------------------------------------------------ 坐标换算
    def world_to_cell(self, x, y):
        info = self.grid.info
        mx = int(math.floor((x - info.origin.position.x) / info.resolution))
        my = int(math.floor((y - info.origin.position.y) / info.resolution))
        return mx, my

    def cell_to_world(self, mx, my):
        info = self.grid.info
        return (info.origin.position.x + (mx + 0.5) * info.resolution,
                info.origin.position.y + (my + 0.5) * info.resolution)

    def robot_pose(self):
        """车在 map 坐标系里的位姿。TF 没起来时返回 None。"""
        for parent, child in (('map', 'base_link'), ('map', 'base_footprint')):
            try:
                tf = self.tf_buffer.lookup_transform(
                    parent, child, Time(), timeout=Duration(seconds=0.3))
            except Exception:
                continue
            t = tf.transform.translation
            return t.x, t.y
        return None

    # ---------------------------------------------------------------- A*
    def _nearest_free(self, mx, my):
        """起点/终点落在障碍或膨胀层里时，找最近的可通行格（BFS 环形扩散）。"""
        h, w = self.inflated.shape
        if 0 <= mx < w and 0 <= my < h and not self.inflated[my, mx]:
            return mx, my
        res = self.grid.info.resolution
        maxr = int(self.snap / res) + 1
        for r in range(1, maxr + 1):
            best, bestd = None, 1e9
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    nx, ny = mx + dx, my + dy
                    if 0 <= nx < w and 0 <= ny < h and not self.inflated[ny, nx]:
                        d = dx * dx + dy * dy
                        if d < bestd:
                            best, bestd = (nx, ny), d
            if best:
                return best
        return None

    def astar(self, start, goal):
        h, w = self.inflated.shape
        sx, sy = start
        gx, gy = goal
        # ★ 语义提醒：self.inflated 里 **True = 障碍**（膨胀后的墙），
        #   所以这里取反才是"可走"。写反了的表现很迷惑：
        #   A* 不报错，但只在墙里走，扩展十几格就说"无路径"。
        free = ~self.inflated

        # 8 邻域。对角线代价 √2（走直线最短），正交 1.0
        NB = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
              (-1, -1, 1.41421356), (-1, 1, 1.41421356),
              (1, -1, 1.41421356), (1, 1, 1.41421356)]

        def heur(x, y):
            # octile 距离：8 邻域下的**可采纳且一致**启发函数。
            # 用欧氏距离也 admissible，但 octile 更紧 → 扩展节点更少。
            dx = abs(x - gx)
            dy = abs(y - gy)
            return (dx + dy) + (1.41421356 - 2.0) * min(dx, dy)

        # g 用 dict 而不是整幅数组：只记录"访问过"的格子，省内存也省初始化时间
        g = {start: 0.0}
        parent = {start: None}
        open_heap = [(heur(sx, sy), 0.0, sx, sy)]
        closed = set()
        order = []            # 扩展顺序，用来做热力图
        n_expanded = 0

        while open_heap:
            _, gcur, x, y = heapq.heappop(open_heap)
            if (x, y) in closed:
                continue
            closed.add((x, y))
            order.append((x, y, gcur))
            n_expanded += 1

            if (x, y) == (gx, gy):
                break

            for dx, dy, cost in NB:
                nx, ny = x + dx, y + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                if not free[ny, nx]:
                    continue
                # 禁止"贴角穿墙"：走对角线时要求两个正交邻格都空
                if dx and dy:
                    if (not free[y, nx]) or (not free[ny, x]):
                        continue
                ng = gcur + cost
                if ng < g.get((nx, ny), 1e18):
                    g[(nx, ny)] = ng
                    parent[(nx, ny)] = (x, y)
                    heapq.heappush(open_heap, (ng + heur(nx, ny), ng, nx, ny))

        if (gx, gy) not in parent:
            return None, order, n_expanded

        path = []
        cur = (gx, gy)
        while cur is not None:
            path.append(cur)
            cur = parent[cur]
        path.reverse()
        return path, order, n_expanded

    # ------------------------------------------------------------- 目标点
    def on_goal(self, msg):
        if self.grid is None:
            self.get_logger().warn('还没收到 /map，先建图再规划')
            return
        self.plan_to(msg.pose.position.x, msg.pose.position.y)

    def try_startup_goal(self):
        if self.pending_goal is None:
            return
        if self.grid is None:
            return
        gx, gy = self.pending_goal
        self.pending_goal = None
        self.plan_to(gx, gy)

    def plan_to(self, gx, gy):
        t0 = time.time()
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().warn('查不到 map→base_link，TF 未就绪')
            return
        sx, sy = pose

        s = self._nearest_free(*self.world_to_cell(sx, sy))
        g = self._nearest_free(*self.world_to_cell(gx, gy))
        if s is None or g is None:
            self.get_logger().warn(
                f'起点({sx:.2f},{sy:.2f}) 或 终点({gx:.2f},{gy:.2f}) 附近 {self.snap:.1f}m '
                f'内没有可通行格 —— 多半是目标点落在地图外/墙里')
            return

        path, order, n_exp = self.astar(s, g)
        dt = time.time() - t0

        if path is None:
            self.get_logger().warn(
                f'A* 未找到路径（扩展 {n_exp} 节点，{dt*1000:.0f} ms）'
                ' —— 目标被墙围住，或 allow_unknown=false 挡住了未知区')
            self.publish_viz(None, order, None)
            return

        # 转成世界坐标
        wpts = [self.cell_to_world(mx, my) for mx, my in path]
        length = sum(math.hypot(wpts[i + 1][0] - wpts[i][0],
                                wpts[i + 1][1] - wpts[i][1])
                     for i in range(len(wpts) - 1))
        straight = math.hypot(gx - sx, gy - sy)
        res = self.grid.info.resolution

        self.get_logger().info(
            f'A* 完成: 路径 {length:.2f} m（直线 {straight:.2f} m，绕行比 '
            f'{length/max(straight,1e-6):.2f}）  扩展 {n_exp} 节点 / '
            f'{self.grid.info.width*self.grid.info.height} 格 = '
            f'{100.0*n_exp/(self.grid.info.width*self.grid.info.height):.1f}%  '
            f'耗时 {dt*1000:.1f} ms  栅格 {res:.2f} m')

        self.stats = dict(length=length, straight=straight, expanded=n_exp,
                          dt=dt, res=res,
                          total=self.grid.info.width * self.grid.info.height)

        # ---- nav_msgs/Path ----
        pm = Path()
        pm.header.frame_id = 'map'
        pm.header.stamp = self.get_clock().now().to_msg()
        for (x, y) in wpts:
            ps = PoseStamped()
            ps.header = pm.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            pm.poses.append(ps)
        # 给每个点算切向 yaw，RViz 开 Arrow 时能看到朝向（教学里讲"路径点是位姿"）
        for i, ps in enumerate(pm.poses):
            j = min(i + 1, len(pm.poses) - 1)
            k = max(i - 1, 0)
            yaw = math.atan2(pm.poses[j].pose.position.y - pm.poses[k].pose.position.y,
                             pm.poses[j].pose.position.x - pm.poses[k].pose.position.x)
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
        self.path_msg = pm

        self.publish_viz(pm, order, (sx, sy, gx, gy))

    # ------------------------------------------------------------- 可视化
    def publish_viz(self, path_msg, order, endpoints):
        arr = MarkerArray()

        # 先清空上一轮的（DELETEALL）
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        if endpoints:
            sx, sy, gx, gy = endpoints
        else:
            sx = sy = gx = gy = 0.0
        stamp = self.get_clock().now().to_msg()

        # ① 搜索热力图：按扩展顺序从蓝渐变到红
        if order:
            heat = Marker()
            heat.header.frame_id = 'map'
            heat.header.stamp = stamp
            heat.ns = 'astar'
            heat.id = 1
            heat.type = Marker.POINTS
            heat.action = Marker.ADD
            heat.scale.x = 0.05
            heat.scale.y = 0.05
            heat.pose.orientation.w = 1.0
            # 关掉深度测试，否则被地图平面盖住看不见
            heat.pose.position.z = 0.02
            n = len(order)
            gmax = max(o[2] for o in order) or 1.0
            step = max(1, n // 20000)
            for i in range(0, n, step):
                mx, my, gcost = order[i]
                x, y = self.cell_to_world(mx, my)
                heat.points.append(Point(x=x, y=y, z=0.02))
                # t 按"到起点的代价"归一化：蓝=离起点近，红=离起点远
                # （用 g 值而不是扩展序号，学生看到的才是真正的代价场）
                t = gcost / gmax
                # 蓝(40,110,255) → 红(255,60,40)；透明度固定 0.55
                c = ColorRGBA()
                c.r = float(40 + (255 - 40) * t) / 255.0
                c.g = float(110 + (60 - 110) * t) / 255.0
                c.b = float(255 + (40 - 255) * t) / 255.0
                c.a = 0.25
                heat.colors.append(c)
            arr.markers.append(heat)

        # ② 最终路径
        if path_msg is not None and path_msg.poses:
            line = Marker()
            line.header.frame_id = 'map'
            line.header.stamp = stamp
            line.ns = 'astar'
            line.id = 2
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.07
            line.pose.position.z = 0.06
            line.color.r = 0.10
            line.color.g = 1.0
            line.color.b = 0.45
            line.color.a = 1.0
            for ps in path_msg.poses:
                line.points.append(Point(x=ps.pose.position.x,
                                         y=ps.pose.position.y, z=0.06))
            arr.markers.append(line)

        # ③ 起点蓝球 / 终点红球
        for idx, (x, y, rgb, txt) in enumerate(
                [(sx, sy, (0.20, 0.65, 1.0), 'START'),
                 (gx, gy, (1.0, 0.25, 0.20), 'GOAL')]):
            sph = Marker()
            sph.header.frame_id = 'map'
            sph.header.stamp = stamp
            sph.ns = 'astar_pts'
            sph.id = 10 + idx
            sph.type = Marker.SPHERE
            sph.action = Marker.ADD
            sph.pose.position.x = float(x)
            sph.pose.position.y = float(y)
            sph.pose.position.z = 0.25
            sph.pose.orientation.w = 1.0
            sph.scale.x = sph.scale.y = sph.scale.z = 0.26
            sph.color.r, sph.color.g, sph.color.b = rgb
            sph.color.a = 1.0
            arr.markers.append(sph)

            t = Marker()
            t.header.frame_id = 'map'
            t.header.stamp = stamp
            t.ns = 'astar_txt'
            t.id = 20 + idx
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = float(x)
            t.pose.position.y = float(y)
            t.pose.position.z = 0.62
            t.pose.orientation.w = 1.0
            t.scale.z = 0.28
            t.color.r, t.color.g, t.color.b = rgb
            t.color.a = 1.0
            t.text = txt
            arr.markers.append(t)

        # ④ 指标牌（默认关闭，见 show_metrics 参数）
        if self.stats and self.show_metrics:
            s = self.stats
            info = Marker()
            info.header.frame_id = 'map'
            info.header.stamp = stamp
            info.ns = 'astar_info'
            info.id = 30
            info.type = Marker.TEXT_VIEW_FACING
            info.action = Marker.ADD
            inf = self.grid.info
            info.pose.position.x = inf.origin.position.x + 0.50 * inf.width * inf.resolution
            info.pose.position.y = inf.origin.position.y + 0.80 * inf.height * inf.resolution
            info.pose.position.z = 0.9
            info.pose.orientation.w = 1.0
            info.scale.z = 0.20
            info.color.r = 1.0
            info.color.g = 1.0
            info.color.b = 1.0
            info.color.a = 1.0
            # ★ 单行：RViz 的 TEXT_VIEW_FACING 对多行文本是**每行各自居中**，
            #   写多行会散成一堆碎片，看着像渲染坏了。要分行就发多个 marker。
            info.text = (f"A*  {s['length']:.2f} m  (straight {s['straight']:.2f} m)"
                         f"  |  expanded {s['expanded']} ({100.0*s['expanded']/s['total']:.1f}%)"
                         f"  |  {s['dt']*1000:.0f} ms")
            arr.markers.append(info)

        self.viz_msg = arr
        self.viz_pub.publish(arr)

    def republish(self):
        if self.path_msg is not None:
            self.path_msg.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.path_msg)
        if self.viz_msg is not None:
            # 只刷新时间戳，点集不动（重发 Markers 的时间戳对 RViz 的 decay 有影响）
            for m in self.viz_msg.markers:
                if m.action != Marker.DELETEALL:
                    m.header.stamp = self.get_clock().now().to_msg()
            self.viz_pub.publish(self.viz_msg)


def main():
    rclpy.init()
    node = AStarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
