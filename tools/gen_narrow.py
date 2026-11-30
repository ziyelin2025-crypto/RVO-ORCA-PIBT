#!/usr/bin/env python3
"""
生成 RVO 论文里的 Narrow Passage 场景：四组 agent 分别在四个角落，每组要走到对角的角落；
中间有四个正方形障碍，围出窄通道，相向而行的两组会在窄通道里相遇。

两种布局（--layout）：

  diamond：四个正方形分别在中心的上、下、左、右，
  相邻两个正方形的角之间留出一条斜向的窄缝，正好落在对角线上。
  左下 ↔ 右上 两组都要穿过左下和右上两条窄缝，在窄缝里迎面相遇。

        A A            B B
        A A   [上]     B B
                   ↗
        [左]   中间   [右]
             ↗
        C C   [下]     D D
        C C            D D
        A → D，D → A，B → C，C → B

  cross（默认，论文 Fig. 9 的布局）：四个正方形在四个象限，中间留出一个“十字形”通道。
  默认尺寸按论文 Fig. 9 量出来的比例：地图 40，正方形边长 6（约 0.15 倍），
  十字通道宽 4（约 0.1 倍），正方形外侧到墙还有很宽的空地，同组 agent 间距 2。

用法：
    python3 tools/gen_narrow.py -o task_examples/narrow.xml
    python3 tools/gen_narrow.py --per-group 25 --gap 3 --type rvo --search thetastar -o task_examples/narrow_rvo.xml
"""

import argparse
import math
import random


def main():
    p = argparse.ArgumentParser(description="生成 Narrow Passage 场景的任务 XML")
    p.add_argument("--layout", default="cross", choices=["cross", "diamond"])
    p.add_argument("--map", type=int, default=40, help="地图边长（格子数，cellsize = 1）")
    p.add_argument("--block", type=int, default=6, help="每个正方形障碍的边长（默认按论文 Fig. 9 的比例：约 0.15 × 地图边长）")
    p.add_argument("--offset", type=int, default=10,
                   help="diamond：正方形中心到地图中心的距离。斜缝宽度 = √2 × (offset − block)")
    p.add_argument("--gap", type=int, default=4, help="cross：十字通道的宽度（论文 Fig. 9 约 0.1 × 地图边长）")
    p.add_argument("--per-group", type=int, default=25, help="每组 agent 数（论文是 25，排成方阵）")
    p.add_argument("--spacing", type=float, default=2.0, help="同组 agent 之间的间距（论文 Fig. 9 约 0.05 × 地图边长）")
    p.add_argument("--size", type=float, default=0.3, help="agent 半径")
    p.add_argument("--reps", type=float, default=0.15, help="安全余量 rEps")
    p.add_argument("--speed", type=float, default=1.0, help="最大速度")
    p.add_argument("--type", default="orca", help="agent 类型：orca / rvo / orca-par / ...")
    p.add_argument("--search", default="direct", choices=["direct", "thetastar"],
                   help="全局规划：direct = 直接朝目标（论文的做法）；thetastar = 沿 Theta* 路径")
    p.add_argument("--timestep", type=float, default=0.1)
    p.add_argument("--sight", type=float, default=3.0, help="感知半径 sightradius")
    p.add_argument("--maxneighbours", type=int, default=50,
                   help="最多考虑多少个邻居。仓库默认 10，在拥挤人群里会让 RVO 大量碰撞；论文是邻居范围内全部考虑")
    p.add_argument("--jitter", type=float, default=0.0, help="起点随机扰动")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("-o", "--out", default="task_examples/narrow.xml")
    args = p.parse_args()

    W = args.map
    c = W / 2

    if args.layout == "diamond":
        h, d = args.block / 2, args.offset
        if d <= args.block:
            raise SystemExit("offset 必须大于 block，否则正方形会重叠、没有缝")
        blocks = [  # (x0, y0, x1, y1)
            (c - h, c + d - h, c + h, c + d + h),  # 上
            (c - h, c - d - h, c + h, c - d + h),  # 下
            (c - d - h, c - h, c - d + h, c + h),  # 左
            (c + d - h, c - h, c + d + h, c + h),  # 右
        ]
        passage = math.sqrt(2) * (d - args.block)
    else:
        half_gap = args.gap / 2
        lo_inner, hi_inner = c - half_gap, c + half_gap
        lo_outer, hi_outer = lo_inner - args.block, hi_inner + args.block
        blocks = [
            (lo_outer, lo_outer, lo_inner, lo_inner),  # 左下
            (hi_inner, lo_outer, hi_outer, lo_inner),  # 右下
            (lo_outer, hi_inner, lo_inner, hi_outer),  # 左上
            (hi_inner, hi_inner, hi_outer, hi_outer),  # 右上
        ]
        passage = args.gap

    for b in blocks:
        if any(v != int(v) for v in b):
            raise SystemExit("障碍物边界没有落在整数格子线上：调整 --map / --block / --offset / --gap 的奇偶")
    lo_outer = min(min(b[0], b[1]) for b in blocks)
    if lo_outer < 2:
        raise SystemExit("障碍物太大，角落里放不下 agent：减小 --block，或增大 --map")

    # 每组排成 k×k 方阵，放在角落里
    k = math.ceil(math.sqrt(args.per_group))
    span = (k - 1) * args.spacing
    margin = 0.5 + args.size
    # 方阵只需要不碰到障碍物就行：检查每个起点离所有正方形都至少有 size 的距离（在后面逐个检查）

    def square(x0, y0, sx, sy):
        """从角落 (x0, y0) 出发，沿 (sx, sy) 方向排一个方阵"""
        pts = []
        for i in range(k):
            for j in range(k):
                if len(pts) < args.per_group:
                    pts.append((x0 + sx * i * args.spacing, y0 + sy * j * args.spacing))
        return pts

    m = margin
    corners = {
        "LL": square(m, m, +1, +1),
        "LR": square(W - m, m, -1, +1),
        "UL": square(m, W - m, +1, -1),
        "UR": square(W - m, W - m, -1, -1),
    }
    # 每组走到对角：位置关于地图中心对称
    opposite = {"LL": "UR", "UR": "LL", "LR": "UL", "UL": "LR"}

    for g, pts in corners.items():
        for (x, y) in pts:
            for x0, y0, x1, y1 in blocks:
                dx = max(x0 - x, 0, x - x1)
                dy = max(y0 - y, 0, y - y1)
                if math.hypot(dx, dy) < args.size + args.reps:
                    raise SystemExit(f"{g} 组的起点 ({x:.1f}, {y:.1f}) 离障碍物太近：减小 --spacing / --per-group，或增大 --map")

    rng = random.Random(args.seed)
    agents = []
    aid = 0
    for g in ["LL", "LR", "UL", "UR"]:
        for (sx, sy) in corners[g]:
            gx, gy = W - sx, W - sy          # 关于中心对称的点，正好落在对角那组的方阵里
            sx += rng.uniform(-args.jitter, args.jitter)
            sy += rng.uniform(-args.jitter, args.jitter)
            agents.append(f'        <agent id="{aid}" start.xr="{sx:.4f}" start.yr="{sy:.4f}" '
                          f'goal.xr="{gx:.4f}" goal.yr="{gy:.4f}"/>')
            aid += 1

    # 栅格：第 0 行是地图最上面一行（y 最大）
    rows = []
    for i in range(W):
        y_center = W - i - 0.5
        row = []
        for j in range(W):
            x_center = j + 0.5
            blocked = any(x0 <= x_center <= x1 and y0 <= y_center <= y1 for x0, y0, x1, y1 in blocks)
            row.append("1" if blocked else "0")
        rows.append("            <row>" + " ".join(row) + "</row>")

    # 多边形障碍：普通障碍逆时针；地图外边界顺时针
    def ccw(x0, y0, x1, y1):
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    obstacles = [[(0, 0), (0, W), (W, W), (W, 0)]] + [ccw(*b) for b in blocks]
    obs_xml = []
    for poly in obstacles:
        verts = "\n".join(f'            <vertex xr="{x}" yr="{y}"/>' for x, y in poly)
        obs_xml.append(f"        <obstacle>\n{verts}\n        </obstacle>")

    xml = f"""<?xml version='1.0' encoding='utf-8'?>
<root>
    <agents number="{len(agents)}" type="{args.type}">
        <default_parameters size="{args.size}" movespeed="{args.speed}" agentsmaxnum="{args.maxneighbours}" timeboundary="5.4" sightradius="{args.sight}" timeboundaryobst="33" reps="{args.reps}"/>
{chr(10).join(agents)}
    </agents>
    <obstacles number="{len(obstacles)}">
{chr(10).join(obs_xml)}
    </obstacles>
    <map>
        <width>{W}</width>
        <height>{W}</height>
        <cellsize>1</cellsize>
        <grid>
{chr(10).join(rows)}
        </grid>
    </map>
    <algorithm>
        <searchtype>{args.search}</searchtype>
        <breakingties>0</breakingties>
        <allowsqueeze>false</allowsqueeze>
        <cutcorners>false</cutcorners>
        <hweight>1</hweight>
        <timestep>{args.timestep}</timestep>
        <delta>0.1</delta>
    </algorithm>
</root>
"""
    with open(args.out, "w", encoding="utf-8") as f:
        f.write(xml)
    print(f"已生成 {args.out}：4 组 × {args.per_group} = {len(agents)} 个 agent，地图 {W}x{W}，"
          f"布局 {args.layout}，通道宽 {passage:.2f}，类型 {args.type}，全局规划 {args.search}")


if __name__ == "__main__":
    main()
