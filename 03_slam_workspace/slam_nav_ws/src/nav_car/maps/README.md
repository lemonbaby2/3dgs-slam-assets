# maps/ —— 地图目录

## 这里放什么

`map_saver_cli` 生成的**两张配套文件**：

| 文件 | 内容 | 缺了会怎样 |
|---|---|---|
| `nav_map.pgm` | 地图图像（黑=障碍，白=空闲，灰=未知） | map_server 直接报错 |
| `nav_map.yaml` | 元数据（分辨率 / 原点 / 阈值） | 地图尺寸算错，机器人定位到天上去 |

**两张必须一起给**，只给一张等于没给。

## 本包里已经有一份实测地图

`nav_map.pgm` / `nav_map.yaml` 是在 DGX spark-a8d2 上用
`01_build_map.sh` 真实建出来的（265×326 格 @ 0.05 m/格）。

- **可以直接拿来跑导航**：把 `04_publish_map.sh` / `05_navigate.sh` 用起来，
  不用先建图。
- **也可以自己重建**：跑 `bash 01_build_map.sh` → `bash 03_save_map.sh`，
  会覆盖这里的文件（`03_save_map.sh` 的保存目录就是本目录）。

## ★ 换了地图，目标点要重算 ★

`scripts/goto_goals.py` 里的 `GOALS` 是 **map 坐标系**的坐标，
换地图后必须重算。**别手填**，用配套脚本：

```bash
python3 scripts/map_goals.py --map maps/nav_map.pgm --n 3
```

它会做连通域分析 + 距离变换，输出走廊中线上的目标点，
并自动避开"建图没覆盖到的边缘带"（在那些地方发目标点，Nav2 会报
"目标被拒绝（通常是越界或在地图外）"）。

## 一个真实教训

这张实测地图的**转角处仍有放射状拖影**，原因与解法见包内 `README.md` 第 7 节：

- 回环误配（`loop_match_minimum_response_fine` 太松）→ 位姿图被拉歪
- 关掉回环（`slam_params_noloop.yaml`）结构清晰但不闭合
- 想要既闭合又干净：**收紧回环判据**（本包默认参数已收紧）
