#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
map_goals.py —— 从地图文件自动算出走廊中线上的导航目标点
===============================================================================
为什么需要这个脚本？

Nav2 的目标点必须给在 **map 坐标系**，而且必须在**空闲区域**里。
手填坐标有三重坑：
  1) 你记得的可能是**世界坐标**（Gazebo 世界里的位置），不是 map 坐标；
     两者差一个"出生点偏移 + SLAM 修正量"。
  2) 换一张地图，之前填的坐标立刻作废。
  3) 点落在障碍里 → Nav2 直接拒绝，日志写
     "目标被拒绝（通常是越界或在地图外）"。

本脚本的算法（确定性、可复现）：
  ① 读 PGM → 障碍（黑）/ 空闲（白）/ 未知（灰）
  ② 把所有"空闲且与起点连通"的格子做成可行走域
     （不可达的孤立白区不算，否则会选到墙另一侧的死角）
  ③ 对可行走域做**距离变换**（到最近障碍的距离）
  ④ 找距离变换的**局部极大值** —— 那就是走廊中线
  ⑤ 按"分块 + 挑点"输出若干个导航目标点

用法：
    python3 map_goals.py --map nav_map.pgm [--n 3] [--out goals.yaml]
"""
import argparse
import os
import sys

import numpy as np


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
        raise ValueError('不是 P5 格式的 PGM')
    w = int(tokens[1]); h = int(tokens[2])
    img = np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
    return img, w, h


def read_yaml_meta(map_yaml):
    """读 resolution / origin。"""
    meta = {'resolution': 0.05, 'origin_x': 0.0, 'origin_y': 0.0}
    if not map_yaml or not os.path.isfile(map_yaml):
        return meta
    txt = open(map_yaml, encoding='utf-8').read()
    import re
    m = re.search(r'resolution:\s*([\d.eE+-]+)', txt)
    if m:
        meta['resolution'] = float(m.group(1))
    m = re.search(r'origin:\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)', txt)
    if m:
        meta['origin_x'] = float(m.group(1))
        meta['origin_y'] = float(m.group(2))
    return meta


def pix_to_world(px, py, h, res, ox, oy):
    """像素坐标 → map 坐标（ROS 栅格地图规范：y 轴从下往上）。"""
    return (ox + (px + 0.5) * res,
            oy + (h - 1 - py + 0.5) * res)


def main():
    ap = argparse.ArgumentParser(description='从地图自动算导航目标点')
    ap.add_argument('--map', required=True, help='nav_map.pgm')
    ap.add_argument('--yaml', default=None, help='nav_map.yaml（默认同名）')
    ap.add_argument('--n', type=int, default=3, help='要几个目标点')
    ap.add_argument('--out', default=None, help='输出 yaml（默认只打印）')
    args = ap.parse_args()

    map_yaml = args.yaml or os.path.splitext(args.map)[0] + '.yaml'
    img, w, h = read_pgm(args.map)
    meta = read_yaml_meta(map_yaml)
    res = meta['resolution']
    ox, oy = meta['origin_x'], meta['origin_y']

    print('=' * 62)
    print(' 地图目标点自动计算')
    print('=' * 62)
    print('地图   : %s  (%d x %d 格)' % (args.map, w, h))
    print('分辨率 : %.3f m/格' % res)
    print('原点   : (%.3f, %.3f)' % (ox, oy))

    # ① 分类：0=障碍  254=空闲  205=未知
    occ = img < 100                 # 障碍
    free = img > 200                # 空闲（含未知？下面单独处理）
    unknown = (img >= 100) & (img <= 200)

    # ② 连通域：从图像左下角附近开始 BFS，只保留与起点连通的空闲区
    #    用 scipy.ndimage.label
    try:
        from scipy import ndimage
        have_scipy = True
    except ImportError:
        have_scipy = False

    # 起点：地图中"离图像中心最近的空闲格"（SLAM 起点通常在场地中央附近）
    free_mask = (~occ) & (~unknown)
    if have_scipy:
        labels, nlab = ndimage.label(free_mask)
        # 取面积最大的连通域 = 主可行走区
        if nlab > 0:
            sizes = ndimage.sum(free_mask, labels, range(1, nlab + 1))
            main = (np.argmax(sizes) + 1)
            reachable = (labels == main)
        else:
            reachable = free_mask
        print('连通域 : %d 个，主区域 %d 格' %
              (nlab, int(reachable.sum())))
    else:
        reachable = free_mask
        print('连通域 : 无 scipy，只用全部空闲格（可能有孤立区）')

    # ③ 距离变换（到最近障碍的距离，单位：格）
    if have_scipy:
        dist = ndimage.distance_transform_edt(reachable)
    else:
        # 简易替代：用多轮膨胀的"深度"近似
        dist = np.zeros_like(reachable, dtype=float)
        cur = reachable.copy()
        d = 0
        while cur.any():
            d += 1
            cur = ndimage.binary_erosion(cur) if have_scipy else cur
            dist[cur] = d
            if d > 60:
                break

    # ④ 找"离墙最远"的点 = 走廊中线
    #    方法：把地图切成若干块，每块取 dist 最大的一格
    best = []
    # 分块要细一点：min/6 在 326 格的图上是 54 格 = 2.7 m，
    # 候选点太少（只有 34 个），大半还落在地图边缘。
    # 改成 min/12 → 约 27 格 = 1.35 m，候选点密度够做筛选用。
    step = max(4, int(min(w, h) / 12))
    for by in range(0, h, step):
        for bx in range(0, w, step):
            blk = dist[by:by + step, bx:bx + step]
            if blk.size == 0:
                continue
            k = int(np.argmax(blk))
            val = float(blk.flat[k])
            if val < 6:            # 离墙不到 6 格（0.3 m），不算中线
                continue
            py, px = by + k // blk.shape[1], bx + k % blk.shape[1]
            wx, wy = pix_to_world(px, py, h, res, ox, oy)
            best.append((val, wx, wy))

    best.sort(reverse=True)
    print('候选中线点 : %d 个' % len(best))

    # ⑤ 贪心选点：彼此间隔至少 2.5 m
    chosen = []
    min_sep = 1.8
    for val, wx, wy in best:
        if all((wx - cx) ** 2 + (wy - cy) ** 2 > min_sep ** 2
               for _, cx, cy in chosen):
            chosen.append((val, wx, wy))
        if len(chosen) >= args.n * 3:
            break

    # ⑤.5 剔除不可靠的点
    #   两类要剔：
    #   (a) 贴着地图边界的 —— 边界往往意味着"建图没覆盖到"，
    #       在那儿发目标点，Nav2 很可能报"目标被拒绝（越界或在地图外）"；
    #   (b) 离墙距离 < 1.0 m 的 —— 那不是走廊中线，是墙角的死角。
    #
    #   ★ 这个"剔除"步骤不是可有可无的：SLAM 建出来的地图边缘
    #     经常有一条"半自由区"的镶边带，在那儿选点必被拒。
    if have_scipy:
        ys, xs = np.where(reachable)
        bx0, bx1 = ox + xs.min() * res, ox + xs.max() * res
        by0, by1 = oy + ys.min() * res, oy + ys.max() * res
        margin = 0.6        # 距边界至少 0.6 m
        min_wall = 0.8      # 离墙至少 0.8 m
        filtered = []
        for val, wx, wy in chosen:
            if not (bx0 + margin <= wx <= bx1 - margin):
                continue
            if not (by0 + margin <= wy <= by1 - margin):
                continue
            if val * res < min_wall:
                continue
            filtered.append((val, wx, wy))
        if filtered:
            chosen = filtered
            print('剔除边界/贴墙点后剩 %d 个' % len(chosen))
        else:
            print('⚠️  严格过滤后没点，用放宽版（只剔除离墙 < 0.5 m 的）')
            chosen = [c for c in chosen if c[0] * res >= 0.5] or chosen

    # 按逆时针排序（从离原点最近的开始），更像一条巡线
    if chosen:
        cx = sum(c[1] for c in chosen) / len(chosen)
        cy = sum(c[2] for c in chosen) / len(chosen)
        chosen.sort(key=lambda c: -((c[1] - cx) * (c[1] - cx) +
                                    (c[2] - cy) * (c[2] - cy)))

    print()
    print('--- 导航目标点（map 坐标系）---')
    goals = []
    for i, (val, wx, wy) in enumerate(chosen):
        yaw = 0.0
        if i + 1 < len(chosen):
            yaw = np.arctan2(chosen[i + 1][2] - wy, chosen[i + 1][1] - wx)
        goals.append((wx, wy, float(yaw)))
        print('  目标 %d: x=%7.3f  y=%7.3f  yaw=%7.3f   (离墙 %.2f m)'
              % (i + 1, wx, wy, yaw, val * res))

    # 提示出生点，方便填初始位姿
    if have_scipy:
        # 起点通常在地图外接矩形的角上（SLAM 起点 = 机器人出生点）
        ys, xs = np.where(reachable)
        # ★ 注意：像素行 py 与 map 的 y 是**反向**的（ROS 地图 y 向上，图像 y 向下）
        #   wy = oy + (h - 1 - py + 0.5) * res
        #   以前这里写成 oy + ys.min()*res，是错的（少了一次翻转），
        #   会导致"地图上边"被当成"地图下边"，选出来的目标点全在场地外面。
        print()
        print('可行走区包围盒 (map 坐标): x %.2f ~ %.2f , y %.2f ~ %.2f'
              % (ox + xs.min() * res, ox + xs.max() * res,
                 oy + (h - 1 - ys.max()) * res, oy + (h - 1 - ys.min()) * res))

    print()
    print('把这三个数填进 scripts/goto_goals.py 的 GOALS：')
    print('GOALS = [' + ', '.join('(%.3f, %.3f, %.4f)' % g for g in goals) + ']')

    if args.out:
        with open(args.out, 'w', encoding='utf-8') as f:
            f.write('# 自动生成：地图走廊中线上的导航目标点\n')
            f.write('# 来源：%s\n' % args.map)
            f.write('goals:\n')
            for i, (wx, wy, yaw) in enumerate(goals):
                f.write('  - {x: %.3f, y: %.3f, yaw: %.4f}\n' % (wx, wy, yaw))
        print('\n已写入: %s' % args.out)


if __name__ == '__main__':
    sys.exit(main())
