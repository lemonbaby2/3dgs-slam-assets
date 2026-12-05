#!/usr/bin/env python3
# =============================================================================
# 06_plots.py —— 把导航过程画成三张图（PPT 8.7 节配套）
# =============================================================================
# 这个脚本干什么：
#   05_navigate.sh 跑完之后，会留下两个文件：
#       /tmp/nav_track.csv       车的**实际轨迹**（每 0.2 s 记一行）
#       /tmp/nav_track.csv.plan 规划器给出的**全局路径**（/plan 话题最后一版）
#   这个脚本把它们画到一张底图（nav_map.pgm）上，输出：
#       nav_result.png  —— 底图 + 规划路径 + 实际轨迹 + 目标点，一张图看全
#
# 为什么必须画图（讲课口径）：
#   Nav2 最常见的"看起来成功其实没到"的坑，是车在原地转圈、
#   或者走了一条和规划完全不同的路。ROS 的日志里看不出来，
#   只有把两条轨迹叠在地图上才看得见：
#       ● 规划路径是虚线，实测轨迹贴着它走  → 控制器正常
#       ● 实测轨迹大幅偏离规划路径          → 控制器参数不对（加速度/最大速度）
#       ● 实测轨迹在原地打转                → 目标点落在障碍里 / 定位漂了
#
# 依赖：pip install matplotlib numpy   （不需要 ROS，纯本地算）
# 用法：
#   python3 06_plots.py                                  # 用默认路径
#   python3 06_plots.py --csv /tmp/nav_track.csv \
#                        --map ~/slam_nav_ws/src/nav_car/maps/nav_map.pgm \
#                        --out ./nav_result.png
#
# 无 matplotlib 时的降级：
#   没装 matplotlib 就退化成"纯 numpy 直接输出 ASCII 地图"，
#   保证在实验室机上（没网、装不了包）也至少能看到轨迹形状。
# =============================================================================
import argparse
import csv
import math
import os
import sys

DEFAULT_CSV = '/tmp/nav_track.csv'
DEFAULT_MAP = os.path.expanduser('~/slam_nav_ws/src/nav_car/maps/nav_map.pgm')
DEFAULT_OUT = 'nav_result.png'


# --------------------------------------------------------------------------
# 中文字体探测 + 中英文标签字典
# --------------------------------------------------------------------------
# ★ 为什么需要这一段：
#   matplotlib 默认字体 DejaVu Sans **不含汉字**，
#   中文标题在图上会变成一个个方框（终端会刷 "Glyph missing from font" 警告）。
#   而学生的机器千差万别：Ubuntu 上一般有 Noto CJK，实验室瘦客户端可能一个中文字体都没有。
#   所以这里做三件事：
#     ① 扫一遍常见中文字体名，找到就用
#     ② 找不到 → 把所有标签换成英文（图还是能看，只是变英文）
#     ③ 绝不因为字体问题让脚本失败 —— 出图优先
#
# 在 Ubuntu 上装中文字体（装完 matplotlib 不用重启）：
#     sudo apt install fonts-noto-cjk
# --------------------------------------------------------------------------

# 中文标签 → 英文标签（找不到中文字体时用这一套）
LABELS = {
    'zh': {
        'title': 'Nav2 导航结果：规划路径 vs 实际轨迹',
        'total': '总路程', 'close': '首尾闭合误差', 'samples': '采样',
        'plan': '规划路径 /plan', 'actual': '实际轨迹 /odom',
        'start': '起点', 'end': '终点', 'goal': '目标点',
        'x': 'x / m', 'y': 'y / m',
        'no_mpl': '（没装 matplotlib，退化成 ASCII 轨迹图）',
        'no_map': '（没有底图，只输出轨迹数据）',
        'no_data': '没有轨迹数据',
        'plan_dot': '规划路径', 'actual_dot': '实际轨迹',
    },
    'en': {
        'title': 'Nav2 result: planned path vs actual trajectory',
        'total': 'total length', 'close': 'closure error', 'samples': 'samples',
        'plan': 'planned path (/plan)', 'actual': 'actual traj (/odom)',
        'start': 'start', 'end': 'end', 'goal': 'goal',
        'x': 'x / m', 'y': 'y / m',
        'no_mpl': '(matplotlib missing -> ASCII fallback)',
        'no_map': '(no map image, trajectory only)',
        'no_data': 'no trajectory data',
        'plan_dot': 'planned', 'actual_dot': 'actual',
    },
}

# 常见中文字体候选（按优先级）
CJK_FONTS = [
    'Noto Sans CJK SC', 'Noto Sans CJK JP', 'Noto Serif CJK SC',
    'Source Han Sans SC', 'Source Han Sans CN', 'WenQuanYi Zen Hei',
    'WenQuanYi Micro Hei', 'Microsoft YaHei', 'SimHei', 'SimSun',
    'PingFang SC', 'Heiti SC', 'Arial Unicode MS',
]


def setup_font():
    """找到中文字体就用中文标签，找不到就用英文标签。

    返回 'zh' 或 'en'。
    """
    try:
        import matplotlib
        from matplotlib import font_manager
    except ImportError:
        return 'en'

    available = set()
    try:
        for f in font_manager.fontManager.ttflist:
            available.add(f.name)
    except Exception:
        pass

    for name in CJK_FONTS:
        if name in available:
            matplotlib.rcParams['font.sans-serif'] = [name, 'DejaVu Sans']
            matplotlib.rcParams['axes.unicode_minus'] = False
            return 'zh'

    # 退一步：按文件路径找（有些系统字体名不友好）
    for path in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                 '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',
                 '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
                 'C:/Windows/Fonts/msyh.ttc',
                 'C:/Windows/Fonts/simhei.ttf'):
        if os.path.isfile(path):
            try:
                font_manager.fontManager.addfont(path)
                matplotlib.rcParams['font.sans-serif'] = [
                    font_manager.FontProperties(fname=path).get_name(),
                    'DejaVu Sans']
                matplotlib.rcParams['axes.unicode_minus'] = False
                return 'zh'
            except Exception:
                continue

    matplotlib.rcParams['axes.unicode_minus'] = False
    return 'en'


def _has_mpl():
    """matplotlib 在不在。用于决定用中文还是英文标签。"""
    try:
        import matplotlib  # noqa: F401
        return True
    except ImportError:
        return False


# --------------------------------------------------------------------------
# 读 PGM 地图（Gazebo / map_saver_cli 存出来的都是 P5 二值图）
# --------------------------------------------------------------------------
def read_pgm(path):
    """返回 (img, resolution, origin_x, origin_y)。

    PGM(P5) 文件结构：
        第 1 行  魔数 P5
        第 2 行  宽 高
        第 3 行  最大灰度值（255）
        之后      原始像素，每个字节一个像素

    ★ 坑：不同工具写的 PGM 头部可能用空格也可能用换行分隔，
      所以不能简单地 split(b'\n') 一次，要逐个 token 读。
    """
    with open(path, 'rb') as f:
        data = f.read()

    # ---- 逐 token 解析头部（跳过以 # 开头的注释行）----
    tokens = []
    idx = 0
    while len(tokens) < 4:
        # 跳过空白
        while idx < len(data) and data[idx:idx + 1].isspace():
            idx += 1
        # 跳过注释
        if data[idx:idx + 1] == b'#':
            while idx < len(data) and data[idx:idx + 1] not in (b'\n', b'\r'):
                idx += 1
            continue
        start = idx
        while idx < len(data) and not data[idx:idx + 1].isspace():
            idx += 1
        tokens.append(data[start:idx])
    idx += 1  # 跳过像素数据前的那个空白字符

    magic = tokens[0]
    if magic != b'P5':
        raise ValueError('不是 P5 格式的 PGM（读到 %s）' % magic.decode())

    w = int(tokens[1])
    h = int(tokens[2])
    maxval = int(tokens[3])
    if maxval > 255:
        raise ValueError('16 位 PGM 本脚本不支持（maxval=%d）' % maxval)

    import numpy as np
    img = np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
    return img, w, h


def read_yaml_meta(map_yaml):
    """从 nav_map.yaml 里读分辨率和原点。

    ★ 这是 SLAM 课最容易错的一步：
      地图图像素坐标的原点在**左下角**（ROS 栅格地图规范），
      图像数组的原点在**左上角**（numpy 惯例）。
      直接把像素坐标当世界坐标用，整张图会上下颠倒 + 平移一整个场地。
      所以必须读 yaml 里的 resolution / origin 换算。
    """
    meta = {'resolution': 0.05, 'origin_x': 0.0, 'origin_y': 0.0}
    if not map_yaml or not os.path.isfile(map_yaml):
        return meta
    try:
        import yaml
    except ImportError:
        # 没有 pyyaml 就用正则手抠，够用了
        with open(map_yaml, encoding='utf-8') as f:
            txt = f.read()
        import re
        m = re.search(r'resolution:\s*([\d.eE+-]+)', txt)
        if m:
            meta['resolution'] = float(m.group(1))
        m = re.search(r'origin:\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)', txt)
        if m:
            meta['origin_x'] = float(m.group(1))
            meta['origin_y'] = float(m.group(2))
        return meta

    with open(map_yaml, encoding='utf-8') as f:
        d = yaml.safe_load(f) or {}
    meta['resolution'] = float(d.get('resolution', meta['resolution']))
    o = d.get('origin', [meta['origin_x'], meta['origin_y']])
    meta['origin_x'] = float(o[0])
    meta['origin_y'] = float(o[1])
    return meta


def pix_to_world(px, py, w, h, res, ox, oy):
    """像素坐标 → 世界坐标（ROS 栅格地图规范）。

        world_x = origin_x + (px + 0.5) * resolution
        world_y = origin_y + (h - 1 - py + 0.5) * resolution
                                    ↑ 这一句是"上下颠倒"的正解

    注意 world_y 用的是 (h-1-py) 而不是 (h-py)：
    像素 py 行对应的是从下往上第 (h-1-py) 行，差半格是像素中心。
    """
    wx = ox + (px + 0.5) * res
    wy = oy + (h - 1 - py + 0.5) * res
    return wx, wy


# --------------------------------------------------------------------------
# 读轨迹
# --------------------------------------------------------------------------
def read_track(csv_path):
    """读轨迹 csv，返回 [(t, x, y, yaw, goal), ...]。

    ★ 本包有两种轨迹 csv，列名不一样，这里自动识别：
      ① goto_goals.py 产的：t, x, y, yaw, goal, odom_x, odom_y, odom_yaw
         （x/y 是 map 坐标系，画在地图上是对的）
      ② auto_explore.py 产的：t, odom_x, odom_y, odom_yaw, map_x, map_y,
         map_yaw, wp, lap, cov
         （优先用 map_x/map_y；建图初期 SLAM 还没定位成功时它们是 nan，
           这时退回 odom_x/odom_y —— 注意 odom 系和 map 系差一个偏移，
           建图阶段本来也画不出最终地图，不影响教学）

    识别依据：看表头有没有 'goal' 列。有 → 格式①；没有 → 格式②。
    """
    rows = []
    if not os.path.isfile(csv_path):
        return rows
    with open(csv_path, encoding='utf-8') as f:
        rd = csv.DictReader(f)
        fields = rd.fieldnames or []
        is_nav = 'goal' in fields
        raw = list(rd)

    if is_nav:
        # ---- 格式①：goto_goals.py，x/y 直接就是 map 系 ----
        for r in raw:
            try:
                rows.append((float(r['t']), float(r['x']), float(r['y']),
                             float(r.get('yaw', 0.0)),
                             int(float(r.get('goal', 0)))))
            except (KeyError, ValueError):
                continue
        return rows

    # ---- 格式②：auto_explore.py ----
    # ★ 关键：**整份文件统一用一套坐标系**，绝不逐行混用。
    #   auto_explore 建图初期 SLAM 还没定位成功，map_x/map_y 是 nan；
    #   如果"这一行 nan 就用 odom、那一行有效就用 map"，
    #   轨迹会在中途坐标系突跳，画出来是一条折断的怪线。
    #   所以先整体判断：只要有任何一行有有效 map 值，就全程用 map，
    #   nan 的行直接跳过（那是建图初期，本来就不该有地图）。
    map_rows = []
    odom_rows = []
    for r in raw:
        try:
            t = float(r['t'])
        except (KeyError, ValueError):
            continue
        mx = _to_float(r.get('map_x')); my = _to_float(r.get('map_y'))
        ox = _to_float(r.get('odom_x')); oy = _to_float(r.get('odom_y'))
        yaw = _to_float(r.get('map_yaw'))
        wp = int(_to_float(r.get('wp')) or 0)
        if mx is not None and my is not None:
            map_rows.append((t, mx, my, yaw or 0.0, wp))
        elif ox is not None and oy is not None:
            odom_rows.append((t, ox, oy, _to_float(r.get('odom_yaw')) or 0.0, wp))

    if map_rows:
        # 有 map 数据 → 用 map，跳过建图初期的 nan 行
        return map_rows
    # 完全没有 map 数据（建图刚开始）→ 退回 odom
    return odom_rows


def _to_float(v):
    """把可能是 'nan' / '' / None 的字段转成 float，失败返回 None。"""
    if v is None:
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    if math.isnan(f) or math.isinf(f):
        return None
    return f


def read_plan(csv_path):
    """读 /tmp/nav_track.csv.plan，返回 [(x, y), ...]。"""
    plan = []
    p = csv_path + '.plan'
    if not os.path.isfile(p):
        return plan
    with open(p, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            try:
                plan.append((float(r['x']), float(r['y'])))
            except (KeyError, ValueError):
                continue
    return plan


# --------------------------------------------------------------------------
# 指标计算（讲课用的数字，全部从实测数据算，不编）
# --------------------------------------------------------------------------
def compute_metrics(track):
    """算三个指标：总路程、绕圈闭合误差、按目标点分段的长度。"""
    if len(track) < 2:
        return {}

    # 总路程（累加每段距离，不是首尾直线距离）
    total = 0.0
    for i in range(1, len(track)):
        total += math.hypot(track[i][1] - track[i - 1][1],
                            track[i][2] - track[i - 1][2])

    # 首尾闭合误差
    close_err = math.hypot(track[-1][1] - track[0][1],
                            track[-1][2] - track[0][2])

    # 按目标点分段
    segs = {}
    for t, x, y, yaw, goal in track:
        segs.setdefault(goal, []).append((t, x, y))
    seg_len = {}
    for g, pts in segs.items():
        s = 0.0
        for i in range(1, len(pts)):
            s += math.hypot(pts[i][1] - pts[i - 1][1],
                            pts[i][2] - pts[i - 1][2])
        seg_len[g] = s

    return {'total_len': total, 'close_err': close_err, 'seg_len': seg_len,
            'n_samples': len(track)}


# --------------------------------------------------------------------------
# 画图（matplotlib）
# --------------------------------------------------------------------------
def plot_with_matplotlib(track, plan, img, w, h, meta, out_path, goals):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    L = LABELS[setup_font()]

    res = meta['resolution']
    ox, oy = meta['origin_x'], meta['origin_y']

    # 地图底图：0=黑(障碍) 205=灰(未知) 254=白(空闲)
    # 直接用灰度显示，并把未知区调淡一点，避免误以为"画错了"
    fig, ax = plt.subplots(figsize=(10, 9), dpi=110)
    ax.imshow(img, cmap='gray', vmin=0, vmax=255,
              extent=[0, w * res, 0, h * res], origin='upper', alpha=0.55)

    # 规划路径（虚线）
    if len(plan) > 1:
        px = [ox + p[0] for p in plan]
        py = [oy + p[1] for p in plan]
        ax.plot(px, py, '--', color='#1f6feb', lw=1.8,
                label=L['plan'], zorder=3)

    # 实际轨迹（实线 + 渐变深浅表示时间）
    if len(track) > 1:
        tx = [ox + t[1] for t in track]
        ty = [oy + t[2] for t in track]
        ax.plot(tx, ty, '-', color='#d1242f', lw=2.0,
                label=L['actual'], zorder=4)
        # 每 25 个采样点打一个点标记，看得出走密了还是走飞了
        ax.scatter(tx[::25], ty[::25], s=18, color='#d1242f', zorder=5,
                   alpha=0.75)

    # 起点 / 终点
    if track:
        ax.plot([ox + track[0][1]], [oy + track[0][2]], 'o',
                color='#2da44e', ms=9, label=L['start'], zorder=6)
        ax.plot([ox + track[-1][1]], [oy + track[-1][2]], 's',
                color='#8250df', ms=9, label=L['end'], zorder=6)

    # 目标点
    for i, (gx, gy) in enumerate(goals):
        ax.plot([gx], [gy], '*', color='#bf8700', ms=16,
                label=L['goal'] if i == 0 else None, zorder=6)

    m = compute_metrics(track)
    title = L['title']
    if m:
        title += (f'\n{L["total"]} {m["total_len"]:.2f} m  |  '
                  f'{L["close"]} {m["close_err"]:.3f} m  |  '
                  f'{L["samples"]} {m["n_samples"]}')
    ax.set_title(title, fontsize=12)
    ax.set_xlabel(L['x'])
    ax.set_ylabel(L['y'])
    ax.set_aspect('equal')
    ax.grid(alpha=0.25, ls=':')
    ax.legend(loc='upper right', fontsize=9, framealpha=0.92)
    fig.tight_layout()
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    return m


# --------------------------------------------------------------------------
# 降级方案：纯 ASCII 输出（没装 matplotlib 也能看）
# --------------------------------------------------------------------------
def plot_ascii(track, plan, img, w, h, meta):
    res = meta['resolution']
    ox, oy = meta['origin_x'], meta['origin_y']

    # 取轨迹的包围盒，按世界坐标映射到字符画布
    pts = [(ox + t[1], oy + t[2]) for t in track]
    if plan:
        pts += [(ox + p[0], oy + p[1]) for p in plan]
    if not pts:
        print(LABELS['en']['no_data'])
        return {}

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    minx, maxx = min(xs), max(xs)
    miny, maxy = min(ys), max(ys)
    spanx = max(maxx - minx, 0.5)
    spany = max(maxy - miny, 0.5)

    CW, CH = 78, 30
    canvas = [[' '] * CW for _ in range(CH)]

    def put(x, y, ch):
        c = int((x - minx) / spanx * (CW - 1))
        r = CH - 1 - int((y - miny) / spany * (CH - 1))
        if 0 <= r < CH and 0 <= c < CW:
            canvas[r][c] = ch

    for p in plan:
        put(ox + p[0], oy + p[1], '.')
    for t in track:
        put(ox + t[1], oy + t[2], '#')
    if track:
        put(ox + track[0][1], oy + track[0][2], 'S')
        put(ox + track[-1][1], oy + track[-1][2], 'E')

    print('+' + '-' * CW + '+')
    for row in canvas:
        print('|' + ''.join(row) + '|')
    print('+' + '-' * CW + '+')
    L = LABELS.get('en')  # ASCII 图用等宽字符画，中文对不齐，一律用英文
    print('  . = %s   # = %s   S = %s   E = %s'
          % (L['plan_dot'], L['actual_dot'], L['start'], L['end']))
    return compute_metrics(track)


# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description='把 Nav2 导航结果画成图（底图 + 规划路径 + 实际轨迹）')
    ap.add_argument('--csv', default=DEFAULT_CSV,
                    help='轨迹 csv（05_navigate.sh 产出，默认 %s）' % DEFAULT_CSV)
    ap.add_argument('--map', default=DEFAULT_MAP,
                    help='地图 pgm 文件（默认 %s）' % DEFAULT_MAP)
    ap.add_argument('--yaml', default=None,
                    help='地图 yaml（默认与 --map 同目录同名.yaml）')
    ap.add_argument('--out', default=DEFAULT_OUT, help='输出 png 路径')
    args = ap.parse_args()

    map_yaml = args.yaml
    if map_yaml is None:
        map_yaml = os.path.splitext(args.map)[0] + '.yaml'

    track = read_track(args.csv)
    plan = read_plan(args.csv)

    L = LABELS[setup_font()] if _has_mpl() else LABELS['en']
    print('=' * 60)
    print(' Nav2 result plotter')
    print('=' * 60)
    print('track csv : %s  (%d rows)' % (args.csv, len(track)))
    print('plan file : %s.plan  (%d points)' % (args.csv, len(plan)))
    print('map       : %s' % args.map)

    if not track:
        print('\n[!] no trajectory data - run 05_navigate.sh first')
        return 1

    m = compute_metrics(track)
    print('\n--- metrics ---')
    print('  total length   : %.2f m' % m['total_len'])
    print('  closure error  : %.3f m' % m['close_err'])
    print('  samples        : %d' % m['n_samples'])
    for g, ln in sorted(m['seg_len'].items()):
        print('  segment %d len  : %.2f m' % (g, ln))

    img = None
    w = h = 0
    if os.path.isfile(args.map):
        try:
            import numpy as np
            img, w, h = read_pgm(args.map)
            print('\nmap image : %d x %d px' % (w, h))
        except Exception as e:
            print('\nmap read failed (%s), trajectory only' % e)
    else:
        print('\nmap image : not found (%s), trajectory only' % args.map)

    meta = read_yaml_meta(map_yaml)
    print('resolution : %.3f m/cell   origin (%.2f, %.2f)' %
          (meta['resolution'], meta['origin_x'], meta['origin_y']))

    goals = [(4.5, -3.5), (4.5, 3.5), (-4.5, 3.5)]
    try:
        import matplotlib  # noqa: F401
        have_mpl = True
    except ImportError:
        have_mpl = False

    if have_mpl and img is not None:
        m2 = plot_with_matplotlib(track, plan, img, w, h, meta,
                                  args.out, goals)
        print('\n[OK] written: %s' % os.path.abspath(args.out))
    else:
        if not have_mpl:
            print('\n' + LABELS['en']['no_mpl'])
        m2 = plot_ascii(track, plan, img, w, h, meta)
        if img is None:
            print('\n' + LABELS['en']['no_map'])

    print('=' * 60)
    return 0


if __name__ == '__main__':
    sys.exit(main())
