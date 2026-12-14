#!/usr/bin/env python3
"""
生成走廊交换场景：左右两个房间，中间一条窄走廊。
左边房间的 agent 要去右边房间，右边的要去左边，所有人都必须穿过同一条走廊。

    +-----------+===========+-----------+
    |  L L L    |           |    R R R  |
    |  L L L    |  墙        |    R R R  |
    |           |           |           |
    |      -----  走廊 ----->           |
    |           |           |           |
    |  L L L    |  墙        |    R R R  |
    +-----------+===========+-----------+

走廊宽度默认 1.0。agent 半径 0.3、安全余量 0.15 时，虚拟直径 0.9 < 1.0：
一次只能过一个人，两个方向的人无法在走廊里错身。
这是纯局部避让（RVO / ORCA）最容易死锁的场景：两队人在走廊里迎面堵住，谁也不退。

全局规划默认用 Theta*（direct 会让 agent 直接撞墙）。

用法：
    python3 tools/gen_corridor.py --per-side 4 --type pibt-rvo -o task_examples/corridor_pibt.xml
"""

import argparse
import math
import random


def main():
    p = argparse.ArgumentParser(description="生成走廊交换场景的任务 XML")
    p.add_argument("--room", type=int, default=11, help="每个房间的边长（格子数）")
    p.add_argument("--length", type=int, default=8, help="走廊长度（格子数）")
    p.add_argument("--width", type=int, default=1, help="走廊宽度（格子数，cellsize = 1）")
    p.add_argument("--per-side", type=int, default=4, help="每个房间的 agent 数")
    p.add_argument("--spacing", type=float, default=2.0, help="同一房间里 agent 的间距")
    p.add_argument("--size", type=float, default=0.3, help="agent 半径")
    p.add_argument("--reps", type=float, default=0.15, help="安全余量 rEps")
    p.add_argument("--speed", type=float, default=1.0)
    p.add_argument("--type", default="pibt-rvo", help="agent 类型：rvo / orca / orca-par / pibt-rvo / ...")
    p.add_argument("--search", default="thetastar", choices=["direct", "thetastar"])
    p.add_argument("--timestep", type=float, default=0.1)
    p.add_argument("--sight", type=float, default=3.0)
    p.add_argument("--maxneighbours", type=int, default=50)
    p.add_argument("--tobs", type=float, default=33.0,
                   help="对障碍物的时间范围 timeboundaryobst（仓库默认 33 秒）")
    p.add_argument("--jitter", type=float, default=0.0)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("-o", "--out", default="task_examples/corridor.xml")
    args = p.parse_args()

    R, L, Wc = args.room, args.length, args.width
    W, H = 2 * R + L, R
    if (H - Wc) % 2:
        raise SystemExit("房间边长和走廊宽度的奇偶要相同，这样走廊才能正好居中")
    y0 = (H - Wc) // 2          # 走廊下沿
    y1 = y0 + Wc                # 走廊上沿
    x0, x1 = R, R + L           # 走廊左右两端

    # 两块墙：走廊上面一块、下面一块
    blocks = [(x0, 0, x1, y0), (x0, y1, x1, H)]

    # 房间里排成方阵（靠房间外侧摆，离走廊口远一点）
    k = math.ceil(math.sqrt(args.per_side))
    # 起点和终点放在格子中心（x = 1.5, 3.5, ...）：Theta* 的路径节点在格子中心，
    # 如果目标正好落在格子边界上，路径的最后一个节点会和目标差半格，agent 可能停在离目标 0.5 的地方
    margin = 1.5
    left_pts = []
    for i in range(k):
        for j in range(k):
            if len(left_pts) < args.per_side:
                x = margin + i * args.spacing
                y = H / 2 + (j - (k - 1) / 2) * args.spacing
                left_pts.append((x, y))
    for x, y in left_pts:
        if x > R - margin or y < margin or y > H - margin:
            raise SystemExit("房间放不下这么多 agent：减小 --per-side / --spacing，或增大 --room")

    rng = random.Random(args.seed)
    agents = []
    aid = 0
    # 左边的人去右边（关于地图竖直中线对称），右边的人去左边
    for (x, y) in left_pts:
        for (sx, sy, gx, gy) in [(x, y, W - x, y), (W - x, y, x, y)]:
            sx += rng.uniform(-args.jitter, args.jitter)
            sy += rng.uniform(-args.jitter, args.jitter)
            agents.append(f'        <agent id="{aid}" start.xr="{sx:.4f}" start.yr="{sy:.4f}" '
                          f'goal.xr="{gx:.4f}" goal.yr="{gy:.4f}"/>')
            aid += 1

    rows = []
    for i in range(H):
        yc = H - i - 0.5
        row = []
        for j in range(W):
            xc = j + 0.5
            blocked = any(bx0 <= xc <= bx1 and by0 <= yc <= by1 for bx0, by0, bx1, by1 in blocks)
            row.append("1" if blocked else "0")
        rows.append("            <row>" + " ".join(row) + "</row>")

    def ccw(bx0, by0, bx1, by1):
        return [(bx0, by0), (bx1, by0), (bx1, by1), (bx0, by1)]

    obstacles = [[(0, 0), (0, H), (W, H), (W, 0)]] + [ccw(*b) for b in blocks]
    obs_xml = []
    for poly in obstacles:
        verts = "\n".join(f'            <vertex xr="{x}" yr="{y}"/>' for x, y in poly)
        obs_xml.append(f"        <obstacle>\n{verts}\n        </obstacle>")

    xml = f"""<?xml version='1.0' encoding='utf-8'?>
<root>
    <agents number="{len(agents)}" type="{args.type}">
        <default_parameters size="{args.size}" movespeed="{args.speed}" agentsmaxnum="{args.maxneighbours}" timeboundary="5.4" sightradius="{args.sight}" timeboundaryobst="{args.tobs}" reps="{args.reps}"/>
{chr(10).join(agents)}
    </agents>
    <obstacles number="{len(obstacles)}">
{chr(10).join(obs_xml)}
    </obstacles>
    <map>
        <width>{W}</width>
        <height>{H}</height>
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
    print(f"已生成 {args.out}：每边 {args.per_side} 个，共 {len(agents)} 个 agent，地图 {W}x{H}，"
          f"走廊 长 {L} 宽 {Wc}，类型 {args.type}，全局规划 {args.search}")


if __name__ == "__main__":
    main()
