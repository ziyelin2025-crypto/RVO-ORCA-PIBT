#!/usr/bin/env python3
"""
生成 RVO 论文里的 Circle 场景：N 个 agent 均匀分布在一个圆上，
每个 agent 的目标是圆上正对面的点。所有人都会在圆心附近相遇，是检验局部避碰最经典的测试。

用法：
    python3 tools/gen_circle.py -n 20 -r 10 -o task_examples/circle_20.xml
    python3 tools/gen_circle.py -n 20 -r 10 --type rvo -o task_examples/circle_20_rvo.xml

生成的地图是空的（没有栅格障碍），只有一个地图外边界。
"""

import argparse
import math
import random


def main():
    p = argparse.ArgumentParser(description="生成 Circle 场景的任务 XML")
    p.add_argument("-n", "--agents", type=int, default=20, help="agent 数量")
    p.add_argument("-r", "--radius", type=float, default=10.0, help="圆的半径")
    p.add_argument("--size", type=float, default=0.3, help="agent 半径")
    p.add_argument("--reps", type=float, default=0.15, help="安全余量 rEps（规划时用的半径 = size + reps）")
    p.add_argument("--speed", type=float, default=1.0, help="最大速度 movespeed")
    p.add_argument("--type", default="orca", help="agent 类型：orca / rvo / ...")
    p.add_argument("--timestep", type=float, default=0.1)
    p.add_argument("--sight", type=float, default=3.0, help="感知半径 sightradius（找邻居的范围）")
    p.add_argument("--maxneighbours", type=int, default=10, help="最多考虑多少个邻居 agentsmaxnum")
    p.add_argument("--jitter", type=float, default=0.0,
                   help="给起点加的随机扰动幅度（打破完全对称，见下方说明）")
    p.add_argument("--seed", type=int, default=0, help="随机种子，保证可复现")
    p.add_argument("-o", "--out", default="task_examples/circle.xml")
    args = p.parse_args()

    # 地图边长：圆的直径 + 两边各留 2 格余量，取整数
    side = math.ceil(2 * args.radius + 4)
    cx = cy = side / 2

    # 完全对称的 Circle 会让 ORCA 进入“对称死锁”：所有 agent 在圆心附近围成一圈，
    # 每个人受到的约束都一样，谁也不让谁，最后全部停住。加一点很小的随机扰动就能打破对称。
    rng = random.Random(args.seed)
    agents = []
    for i in range(args.agents):
        theta = 2 * math.pi * i / args.agents
        sx, sy = cx + args.radius * math.cos(theta), cy + args.radius * math.sin(theta)
        gx, gy = cx - args.radius * math.cos(theta), cy - args.radius * math.sin(theta)  # 正对面
        sx += rng.uniform(-args.jitter, args.jitter)
        sy += rng.uniform(-args.jitter, args.jitter)
        agents.append(f'        <agent id="{i}" start.xr="{sx:.4f}" start.yr="{sy:.4f}" '
                      f'goal.xr="{gx:.4f}" goal.yr="{gy:.4f}"/>')

    # 空栅格：每行 side 个 0
    row = " ".join(["0"] * side)
    grid = "\n".join(f"            <row>{row}</row>" for _ in range(side))

    xml = f"""<?xml version='1.0' encoding='utf-8'?>
<root>
    <agents number="{args.agents}" type="{args.type}">
        <default_parameters size="{args.size}" movespeed="{args.speed}" agentsmaxnum="{args.maxneighbours}" timeboundary="5.4" sightradius="{args.sight}" timeboundaryobst="33" reps="{args.reps}"/>
{chr(10).join(agents)}
    </agents>
    <obstacles number="1">
        <obstacle>
            <vertex xr="0" yr="0"/>
            <vertex xr="0" yr="{side}"/>
            <vertex xr="{side}" yr="{side}"/>
            <vertex xr="{side}" yr="0"/>
        </obstacle>
    </obstacles>
    <map>
        <width>{side}</width>
        <height>{side}</height>
        <cellsize>1</cellsize>
        <grid>
{grid}
        </grid>
    </map>
    <algorithm>
        <searchtype>direct</searchtype>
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
    print(f"已生成 {args.out}：{args.agents} 个 agent，圆半径 {args.radius}，地图 {side}x{side}，类型 {args.type}，扰动 {args.jitter}，种子 {args.seed}")


if __name__ == "__main__":
    main()
