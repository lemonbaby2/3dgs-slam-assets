#!/usr/bin/env python3
# =============================================================================
# 08_plot_growth.py —— 把多张地图快照拼成一张「地图生长对比图」
# =============================================================================
# 用途：
#   07_map_growth.sh 会隔一段时间存一张地图快照（growth_01.pgm ... growth_08.pgm）。
#   这个脚本把它们按时间顺序排成一张大图，每张图下面标时刻和"已探索格子数"，
#   学生一眼就能看出地图是怎么长出来的：
#       第 1 张：只有车周围一小圈（激光只能看到眼前）
#       中间几张：走廊逐渐连成线，墙角的直角慢慢出现
#       最后一张：整张场地闭合，中央块和四根柱子都清晰
#
# 顺带算一个量化指标：**覆盖率随时间的增长曲线**，
# 这个曲线是 SLAM 课最有说服力的一张图 —— 它同时回答两个问题：
#   ① 建图效率（曲线多快接近 100%）
#   ② 建图是否卡住（曲线突然不涨了 = 机器人卡墙 / 回环失败）
#
# 依赖：pip install matplotlib numpy
# 用法：
#   python3 08_plot_growth.py --dir ~/slam_nav_ws/src/nav_car/maps/growth
#   python3 08_plot_growth.py --dir ... --out growth.png
# =============================================================================
import argparse
import glob
import os
import re
import sys


def read_pgm(path):
    """读 P5 二值 PGM，返回 (img, w, h)。"""
    with open(path, 'rb') as f:
        data = f.read()
    tokens = []
    idx = 0
    while len(tokens) < 4:
        while idx < len(data) and data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            while idx < len(data) and data[idx:idx + 1] not in (b'\n', b'\r'):
                idx += 1
            continue
        start = idx
        while idx < len(data) and not data[idx:idx + 1].isspace():
            idx += 1
        tokens.append(data[start:idx])
    idx += 1
    if tokens[0] != b'P5':
        raise ValueError('不是 P5 格式: %s' % tokens[0].decode())
    w = int(tokens[1]); h = int(tokens[2])
    import numpy as np
    img = np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
    return img, w, h


def known_ratio(img):
    """已探索比例：像素值 != 205（205 = 未知区域）的格子占比。"""
    import numpy as np
    known = np.count_nonzero(img != 205)
    return 100.0 * known / img.size


def main():
    ap = argparse.ArgumentParser(description='地图生长过程拼图')
    ap.add_argument('--dir', required=True, help='快照目录（含 growth_*.pgm）')
    ap.add_argument('--out', default='map_growth.png', help='输出 png')
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, 'growth_*.pgm')))
    if not files:
        # 也接受任意 *.pgm（排除最终地图）
        files = sorted(glob.glob(os.path.join(args.dir, '*.pgm')))
    if not files:
        print('❌ %s 里没有找到 pgm 快照' % args.dir)
        return 1

    print('找到 %d 张快照：' % len(files))
    for f in files:
        print('  ' + os.path.basename(f))

    try:
        import numpy as np
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('\n⚠️  没装 matplotlib / numpy，无法拼图。')
        print('    pip install matplotlib numpy')
        print('\n退化为文本输出（每张图的已探索比例）：')
        for f in files:
            try:
                img, w, h = read_pgm(f)
                print('  %-28s %4dx%-4d  已探索 %5.1f%%' %
                      (os.path.basename(f), w, h, known_ratio(img)))
            except Exception as e:
                print('  %-28s 读取失败 %s' % (os.path.basename(f), e))
        return 0

    n = len(files)
    # 决定网格：优先 4 列
    ncol = 4 if n > 4 else n
    nrow = (n + ncol - 1) // ncol

    fig, axes = plt.subplots(nrow, ncol, figsize=(3.6 * ncol, 3.8 * nrow),
                             dpi=100)
    axes = np.atleast_1d(axes).ravel()

    ratios = []
    for ax, f in zip(axes, files):
        img, w, h = read_pgm(f)
        r = known_ratio(img)
        ratios.append(r)
        ax.imshow(img, cmap='gray', vmin=0, vmax=255)
        ax.set_title('%s\n已探索 %.1f%%' % (os.path.basename(f).replace('.pgm', ''), r),
                     fontsize=9)
        ax.axis('off')

    # 多余的子图藏掉
    for ax in axes[n:]:
        ax.axis('off')

    fig.suptitle('SLAM 建图过程：地图是怎么一格一格长出来的\n'
                 '（每个子图 = 一次 map_saver_cli 快照，数字 = 已探索区域占比）',
                 fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(args.out, dpi=100)
    plt.close(fig)

    # 覆盖率增长曲线
    curve_path = os.path.splitext(args.out)[0] + '_coverage.png'
    fig2, ax2 = plt.subplots(figsize=(7, 4), dpi=110)
    ax2.plot(range(1, len(ratios) + 1), ratios, 'o-', color='#1f6feb', lw=2)
    ax2.set_xlabel('快照序号（时间顺序）')
    ax2.set_ylabel('已探索区域占比 / %')
    ax2.set_ylim(0, 105)
    ax2.set_title('建图效率曲线：曲线变平 = 建图卡住了')
    ax2.grid(alpha=0.3, ls=':')
    fig2.tight_layout()
    fig2.savefig(curve_path, dpi=110)
    plt.close(fig2)

    print('\n✅ 已输出:')
    print('   %s' % os.path.abspath(args.out))
    print('   %s' % os.path.abspath(curve_path))
    print('\n--- 覆盖率序列 ---')
    for i, r in enumerate(ratios, 1):
        bar = '#' * int(r / 2)
        print('  %2d  %5.1f%%  %s' % (i, r, bar))

    # 诊断建议
    if len(ratios) >= 3:
        tail = ratios[-1] - ratios[-2]
        if tail < 0.5:
            print('\n⚠️  最后一段几乎没增长（%+.1f%%）：' % tail)
            print('    可能原因：① 机器人卡在墙里出不来  ② 回环检测误判导致地图被拉歪')
            print('    查法：bash 02_watch_map.sh 看 /scan 还在不在涨、TF 通不通')
    return 0


if __name__ == '__main__':
    sys.exit(main())
