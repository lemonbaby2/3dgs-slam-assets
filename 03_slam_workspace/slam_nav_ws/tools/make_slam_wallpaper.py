#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
生成 SLAM 建图课程桌面壁纸（1920x1080）
在 DGX Ubuntu 24.04 / GNOME 46 桌面上作为课程标识
"""
import math
import os
import random

from PIL import Image, ImageDraw, ImageFont

W, H = 1920, 1080
OUT = os.path.expanduser("~/Desktop/SLAM建图课/slam_course_wallpaper.png")

# ---------- 字体挑选（全部用系统自带，避免缺字）----------
CAND_SANS = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/arphic/uming.ttc",
]
CAND_KAI = [
    "/usr/share/fonts/truetype/arphic/ukai.ttc",
    "/usr/share/fonts/opentype/noto/NotoSerifCJK-Bold.ttc",
]


def pick(cands, fallback="/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
    for c in cands:
        if os.path.exists(c):
            return c
    return fallback


F_SANS = pick(CAND_SANS)
F_KAI = pick(CAND_KAI)


def font(path, size):
    try:
        return ImageFont.truetype(path, size)
    except Exception:
        return ImageFont.load_default()


# ---------- 画布：深蓝到墨黑渐变 ----------
img = Image.new("RGB", (W, H), (10, 14, 24))
d = ImageDraw.Draw(img)
for y in range(H):
    t = y / H
    r = int(12 + 10 * (1 - t))
    g = int(18 + 22 * (1 - t))
    b = int(34 + 46 * (1 - t))
    d.line([(0, y), (W, y)], fill=(r, g, b))

# ---------- 右侧：模拟 SLAM 栅格地图 + 激光射线 ----------
random.seed(20261201)
MAP_X0, MAP_Y0 = 1040, 118
CELL = 25
COLS, ROWS = 34, 34
RC, RR = 17, 17          # 机器人所在格
occ = set()
for _ in range(190):
    occ.add((random.randint(2, COLS - 3), random.randint(2, ROWS - 3)))
# 机器人周围 7 格半径清空，保证射线有可视长度
for cx in range(COLS):
    for cy in range(ROWS):
        if math.hypot(cx - RC, cy - RR) < 7:
            occ.discard((cx, cy))

free_cells = []
for cx in range(COLS):
    for cy in range(ROWS):
        if (cx, cy) not in occ:
            free_cells.append((cx, cy))

# 格子底
for cx in range(COLS):
    for cy in range(ROWS):
        x0 = MAP_X0 + cx * CELL
        y0 = MAP_Y0 + cy * CELL
        if (cx, cy) in occ:
            d.rectangle([x0, y0, x0 + CELL - 2, y0 + CELL - 2], fill=(58, 92, 140))
        else:
            d.rectangle([x0, y0, x0 + CELL - 2, y0 + CELL - 2], fill=(22, 32, 50))

# 激光射线（从机器人位置发散，遇占用格终止）
ROBOT = (MAP_X0 + RC * CELL + CELL // 2, MAP_Y0 + RR * CELL + CELL // 2)
MAXR = 300
for ang in range(0, 360, 6):
    a = math.radians(ang)
    end = None
    for rr in range(8, MAXR, 3):
        px = ROBOT[0] + rr * math.cos(a)
        py = ROBOT[1] + rr * math.sin(a)
        cx = int((px - MAP_X0) // CELL)
        cy = int((py - MAP_Y0) // CELL)
        if not (0 <= cx < COLS and 0 <= cy < ROWS):
            break
        if (cx, cy) in occ:
            end = (px, py)
            break
    if end:
        d.line([ROBOT, end], fill=(48, 132, 200), width=1)
        d.ellipse([end[0] - 2.5, end[1] - 2.5, end[0] + 2.5, end[1] + 2.5],
                  fill=(90, 210, 255))
    else:
        d.line([ROBOT, (ROBOT[0] + MAXR * math.cos(a),
                        ROBOT[1] + MAXR * math.sin(a))], fill=(32, 88, 140), width=1)

# 机器人本体 + 朝向
d.ellipse([ROBOT[0] - 14, ROBOT[1] - 14, ROBOT[0] + 14, ROBOT[1] + 14],
          fill=(255, 96, 64), outline=(255, 214, 196), width=3)
d.line([ROBOT, (ROBOT[0] + 52, ROBOT[1] - 34)], fill=(255, 96, 64), width=5)
d.ellipse([ROBOT[0] + 46, ROBOT[1] - 40, ROBOT[0] + 62, ROBOT[1] - 24],
          fill=(255, 200, 80))

# 地图外框
d.rectangle([MAP_X0 - 7, MAP_Y0 - 7,
             MAP_X0 + COLS * CELL + 5, MAP_Y0 + ROWS * CELL + 5],
            outline=(70, 130, 190), width=3)

# 图注：放在雷达图内部左上角，避免被桌面图标压住
d.rectangle([MAP_X0 + 8, MAP_Y0 + 8, MAP_X0 + 452, MAP_Y0 + 74], fill=(10, 17, 30))
d.text((MAP_X0 + 16, MAP_Y0 + 14),
       "/map occupancyGrid · 0.05 m/px · 260 × 222",
       font=font(F_SANS, 20), fill=(125, 175, 220))
d.text((MAP_X0 + 16, MAP_Y0 + 44),
       "青色射线 = /scan 激光    蓝块 = 障碍（被占据）",
       font=font(F_SANS, 20), fill=(125, 175, 220))

# ---------- 左侧文字 ----------
LX = 96
d.rectangle([LX - 22, 148, LX - 14, 172], fill=(0, 200, 180))
d.text((LX, 140), "机器学习 Python 实战与智能机器人应用技术",
       font=font(F_SANS, 34), fill=(150, 205, 240))

d.text((LX - 6, 208), "第 8—9 章", font=font(F_SANS, 46), fill=(255, 190, 90))
d.text((LX - 6, 272), "SLAM 建图", font=font(F_SANS, 104), fill=(255, 255, 255))
d.text((LX - 6, 396), "与 slam_toolbox 工程实践", font=font(F_KAI, 56), fill=(190, 225, 255))

# 分隔线
d.line([(LX, 496), (LX + 780, 496)], fill=(60, 100, 150), width=2)

# 环境信息块
env_lines = [
    ("仿真环境", "ROS 2 Jazzy  ·  Gazebo Harmonic 8.11  ·  DGX spark-a8d2"),
    ("本章工作空间", "~/slam_nav_ws      （nav_car 包 · 12 个源文件）"),
    ("代码量", "Python 1 260 行   C++ / CMake / launch / YAML 全套"),
]
yy = 530
for k, v in env_lines:
    d.text((LX, yy), k, font=font(F_SANS, 26), fill=(0, 190, 170))
    d.text((LX + 210, yy + 2), v, font=font(F_SANS, 25), fill=(205, 218, 235))
    yy += 52

# 验证判据块
d.rectangle([LX - 18, 706, LX + 792, 952], fill=(16, 26, 42), outline=(45, 85, 130), width=2)
d.text((LX, 722), "实测验证判据（DGX 真机  ROS_DOMAIN_ID=48）",
       font=font(F_SANS, 27), fill=(255, 190, 90))

checks = [
    ("slam_toolbox 生命周期", "active [3]"),
    ("/map  分辨率 / 尺寸", "0.05 m/px  ·  260 × 222"),
    ("/scan 激光频率", "9.60 Hz"),
    ("TF  map → base_link", "可查询"),
]
yy = 768
for k, v in checks:
    d.text((LX + 4, yy), "✓", font=font(F_SANS, 26), fill=(70, 225, 130))
    d.text((LX + 40, yy), k, font=font(F_SANS, 24), fill=(198, 212, 230))
    d.text((LX + 430, yy), v, font=font(F_SANS, 24), fill=(255, 255, 255))
    yy += 44

# 底部状态条
d.rectangle([LX - 18, 972, LX + 792, 1024], fill=(18, 62, 44), outline=(60, 190, 120), width=2)
d.text((LX + 4, 982), "验证结果  PASS = 10    FAIL = 0     全部通过",
       font=font(F_SANS, 28), fill=(120, 245, 165))

d.text((LX, 1036), "广州现代信息工程职业技术学院  ·  李梓鹏  ·  2026-12-02",
       font=font(F_SANS, 21), fill=(120, 145, 175))


os.makedirs(os.path.dirname(OUT), exist_ok=True)
img.save(OUT, "PNG", optimize=True)
print("壁纸已生成:", OUT, os.path.getsize(OUT) // 1024, "KB")
