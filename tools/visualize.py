#!/usr/bin/env python3
"""
把 ORCA-algorithm 的 XML 日志画成动画。

用法（先用 -DFULL_LOG_FLAG=ON 编译，再跑一次仿真得到 *_log.xml）：
    python3 tools/visualize.py task_examples/0_task_20_log.xml                 # 弹出窗口播放
    python3 tools/visualize.py task_examples/0_task_20_log.xml -o anim.mp4     # 存成视频（需要 ffmpeg）
    python3 tools/visualize.py task_examples/0_task_20_log.xml -o anim.gif     # 存成 GIF
    python3 tools/visualize.py LOG.xml --frame 300 -o snap.png                 # 只画第 300 步的静态图

设计原则：只依赖日志格式，不依赖具体算法。
  - 必需字段：每个 <step> 的 xr、yr（位置）。
  - 已知的可选字段：next.xr、next.yr（当前路点）。
  - 其他任何 <step> 属性都会被收集到 Track.extras 里。以后给 RVO / PIBT
    在 C++ 日志里加新字段（比如 mode、vx、vy、cell.xr、cell.yr），这个脚本
    不用改也能读；要画出来，只需要在 OVERLAYS 里加一个函数。
"""

import argparse
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.patches import Circle, Polygon, Rectangle

KNOWN_STEP_ATTRS = {"number", "xr", "yr", "next.xr", "next.yr"}


# ----------------------------------------------------------------------------
# 数据结构
# ----------------------------------------------------------------------------
@dataclass
class Track:
    """一个 agent 的完整轨迹。所有数组长度都是 n_steps。"""
    agent_id: int
    radius: float
    goal: np.ndarray                 # (2,)
    pos: np.ndarray                  # (n_steps, 2)
    waypoint: np.ndarray | None      # (n_steps, 2)，日志里没有就是 None
    path_found: bool
    extras: dict = field(default_factory=dict)  # 其他 step 属性，名字 -> (n_steps,) 数组


@dataclass
class Scene:
    width: int
    height: int
    cellsize: float
    grid: np.ndarray                 # (height, width)，1 = 障碍格，第 0 行是地图最上面一行
    obstacles: list                  # 每个元素是 (k, 2) 的多边形顶点
    timestep: float
    agent_type: str
    summary: dict
    tracks: list

    @property
    def n_steps(self):
        return max(len(t.pos) for t in self.tracks)


# ----------------------------------------------------------------------------
# 读日志
# ----------------------------------------------------------------------------
def _float_or_str(v):
    try:
        return float(v)
    except ValueError:
        return v


def load_log(path):
    root = ET.parse(path).getroot()

    # --- agents：半径和目标 ---
    agents_el = root.find("agents")
    default_size = float(agents_el.find("default_parameters").get("size"))
    agent_info = {}
    for a in agents_el.findall("agent"):
        aid = int(a.get("id"))
        agent_info[aid] = {
            "radius": float(a.get("size", default_size)),
            "goal": np.array([float(a.get("goal.xr")), float(a.get("goal.yr"))]),
        }

    # --- map ---
    map_el = root.find("map")
    width = int(map_el.findtext("width"))
    height = int(map_el.findtext("height"))
    cellsize = float(map_el.findtext("cellsize", default="1"))
    rows = [[int(c != "0") for c in r.text.split()] for r in map_el.find("grid").findall("row")]
    grid = np.array(rows, dtype=int)

    # --- 静态障碍（用于 ORCA/RVO 避障的多边形） ---
    obstacles = []
    obs_el = root.find("obstacles")
    if obs_el is not None:
        for o in obs_el.findall("obstacle"):
            pts = [(float(v.get("xr")), float(v.get("yr"))) for v in o.findall("vertex")]
            if pts:
                obstacles.append(np.array(pts))

    timestep = float(root.find("algorithm").findtext("timestep"))

    # --- log ---
    log_el = root.find("log")
    if log_el is None:
        sys.exit("日志里没有 <log>：编译时要加 -DFULL_LOG_FLAG=ON")
    summary = {k: _float_or_str(v) for k, v in log_el.find("summary").attrib.items()}

    tracks = []
    for a in log_el.findall("agent"):
        aid = int(a.get("id"))
        path_el = a.find("path")
        steps = path_el.findall("step")
        steps.sort(key=lambda s: int(s.get("number")))
        pos = np.array([[float(s.get("xr")), float(s.get("yr"))] for s in steps])
        waypoint = None
        if steps and steps[0].get("next.xr") is not None:
            waypoint = np.array([[float(s.get("next.xr")), float(s.get("next.yr"))] for s in steps])
        extras = {}
        extra_keys = set().union(*(s.attrib.keys() for s in steps)) - KNOWN_STEP_ATTRS
        for k in sorted(extra_keys):
            extras[k] = np.array([_float_or_str(s.get(k, "nan")) for s in steps], dtype=object)
        info = agent_info.get(aid, {"radius": default_size, "goal": pos[-1]})
        tracks.append(Track(aid, info["radius"], info["goal"], pos, waypoint,
                            path_el.get("pathfound") == "true", extras))

    tracks.sort(key=lambda t: t.agent_id)
    return Scene(width, height, cellsize, grid, obstacles, timestep,
                 agents_el.get("type", "?"), summary, tracks)


def pad_to(arr, n):
    """agent 提前到达后日志就不再记录，用最后一个值补齐到 n 步。"""
    if arr is None or len(arr) >= n:
        return arr
    return np.concatenate([arr, np.repeat(arr[-1:], n - len(arr), axis=0)])


# ----------------------------------------------------------------------------
# 可选图层：以后 RVO / PIBT 往日志里加字段，就在这里加对应的画法
# 每个函数签名：(ax, scene, t) -> list[artist]，只在需要的字段存在时才画
# ----------------------------------------------------------------------------
def overlay_waypoints(ax, scene, t, state):
    """agent 到当前路点的虚线。"""
    if "wp_lines" not in state:
        state["wp_lines"] = [ax.plot([], [], ls="--", lw=0.6, color=state["colors"][i], alpha=0.7)[0]
                             if tr.waypoint is not None else None
                             for i, tr in enumerate(scene.tracks)]
    out = []
    for i, tr in enumerate(scene.tracks):
        line = state["wp_lines"][i]
        if line is None:
            continue
        p, w = tr.pos[t], tr.waypoint[t]
        line.set_data([p[0], w[0]], [p[1], w[1]])
        out.append(line)
    return out


OVERLAYS = {
    "waypoints": overlay_waypoints,
    # 示例（以后加）：
    # "pibt_cells": overlay_pibt_cells,   # 读 extras["cell.xr"], extras["cell.yr"]，把预留格子涂色
    # "mode":       overlay_mode,         # 读 extras["mode"]，协调模式的 agent 换颜色
}


# ----------------------------------------------------------------------------
# 画图
# ----------------------------------------------------------------------------
def signed_area(poly):
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)


def draw_static(ax, scene, show_grid):
    H, W, cs = scene.height, scene.width, scene.cellsize
    # 栅格障碍：第 i 行（从上往下数）对应 y ∈ [(H-1-i)*cs, (H-i)*cs]
    for i in range(H):
        for j in range(W):
            if scene.grid[i, j]:
                ax.add_patch(Rectangle((j * cs, (H - 1 - i) * cs), cs, cs,
                                       facecolor="0.85", edgecolor="none", zorder=0))
    for poly in scene.obstacles:
        # ORCA 的约定：障碍物顶点按逆时针排列（面积为正）。顺时针的多边形（面积为负）
        # 是地图外边界，“里面”才是可通行区域，所以只画轮廓、不填充。
        if signed_area(poly) < 0:
            ax.add_patch(Polygon(poly, closed=True, fill=False, edgecolor="0.3", lw=1.0, zorder=1))
        else:
            ax.add_patch(Polygon(poly, closed=True, facecolor="0.55", edgecolor="0.3", lw=0.5, zorder=1))
    if show_grid:
        for x in np.arange(0, W * cs + 1e-9, cs):
            ax.axvline(x, color="0.9", lw=0.3, zorder=0)
        for y in np.arange(0, H * cs + 1e-9, cs):
            ax.axhline(y, color="0.9", lw=0.3, zorder=0)
    ax.set_xlim(0, W * cs)
    ax.set_ylim(0, H * cs)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])


def colors_by_start_angle(scene):
    """按起点相对地图中心的方位角上色（色相环），和 RVO 论文的配图一样：
    - Circle：沿着圆一圈渐变成彩虹色，正对面的 agent 颜色互补
    - Narrow passage：同一个角落出发的 agent 方位角接近，颜色相近；四个角落四种色调
    颜色只由起点决定，所以同一个场景每次画出来都一样。"""
    cx = scene.width * scene.cellsize / 2
    cy = scene.height * scene.cellsize / 2
    colors = []
    for tr in scene.tracks:
        x, y = tr.pos[0]
        hue = (np.arctan2(y - cy, x - cx) / (2 * np.pi)) % 1.0
        colors.append(matplotlib.colors.hsv_to_rgb((hue, 0.85, 0.9)))
    return colors


def build(scene, args):
    n = scene.n_steps
    for tr in scene.tracks:
        tr.pos = pad_to(tr.pos, n)
        tr.waypoint = pad_to(tr.waypoint, n)
        tr.extras = {k: pad_to(v, n) for k, v in tr.extras.items()}

    colors = colors_by_start_angle(scene)

    fig, ax = plt.subplots(figsize=(args.size, args.size))
    draw_static(ax, scene, args.grid)

    # 目标点
    for c, tr in zip(colors, scene.tracks):
        ax.plot(*tr.goal, marker="x", ms=5, mew=1.2, color=c, zorder=2)

    circles, labels, trails = [], [], []
    for c, tr in zip(colors, scene.tracks):
        circ = Circle(tr.pos[0], tr.radius, facecolor=c, edgecolor="k", lw=0.5, zorder=4)
        ax.add_patch(circ)
        circles.append(circ)
        trails.append(ax.plot([], [], lw=0.8, color=c, alpha=0.6, zorder=3)[0])
        labels.append(ax.text(*tr.pos[0], str(tr.agent_id), fontsize=5, ha="center",
                              va="center", zorder=5) if args.ids else None)

    title = ax.set_title("")
    state = {"colors": colors}
    radii = np.array([tr.radius for tr in scene.tracks])
    min_dist = radii[:, None] + radii[None, :]

    def update(t):
        artists = []
        P = np.array([tr.pos[t] for tr in scene.tracks])
        # 碰撞检测：两个圆心距离 < 半径之和，就把边框标红
        D = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=-1)
        np.fill_diagonal(D, np.inf)
        colliding = (D < min_dist - 1e-6).any(axis=1)
        # PIBT-RVO：这一步通过优先级继承决定速度（被别人推）的 agent，日志里 inherited = 1
        inherited = np.array([float(tr.extras["inherited"][t]) > 0.5 if "inherited" in tr.extras else False
                              for tr in scene.tracks])
        for i, tr in enumerate(scene.tracks):
            circles[i].center = P[i]
            # 边框：碰撞 = 红色（优先显示），继承了优先级 = 绿色，其他 = 黑色细线
            if colliding[i]:
                circles[i].set_edgecolor("red")
                circles[i].set_linewidth(2.0)
            elif inherited[i]:
                circles[i].set_edgecolor("limegreen")
                circles[i].set_linewidth(2.5)
            else:
                circles[i].set_edgecolor("k")
                circles[i].set_linewidth(0.5)
            lo = max(0, t - args.trail)
            trails[i].set_data(tr.pos[lo:t + 1, 0], tr.pos[lo:t + 1, 1])
            artists += [circles[i], trails[i]]
            if labels[i] is not None:
                labels[i].set_position(P[i])
                artists.append(labels[i])
        for name in args.overlays:
            artists += OVERLAYS[name](ax, scene, t, state)
        done = sum(np.linalg.norm(tr.pos[t] - tr.goal) < tr.radius for tr in scene.tracks)
        title.set_text(f"{scene.agent_type} | step {t}/{n - 1} | t = {t * scene.timestep:.1f} s | "
                       f"at goal {done}/{len(scene.tracks)} | colliding {int(colliding.sum())} | inherited {int(inherited.sum())}")
        artists.append(title)
        return artists

    return fig, update, n


def main():
    p = argparse.ArgumentParser(description="ORCA-algorithm 日志可视化")
    p.add_argument("log", help="*_log.xml 文件")
    p.add_argument("-o", "--out", help="输出文件：.mp4 / .gif / .png。不填就弹窗播放")
    p.add_argument("--fps", type=int, default=20)
    p.add_argument("--stride", type=int, default=2, help="每隔几步画一帧（日志很长时加大）")
    p.add_argument("--trail", type=int, default=40, help="轨迹尾巴长度（步数）")
    p.add_argument("--frame", type=int, help="只画这一步的静态图")
    p.add_argument("--size", type=float, default=8, help="图的大小（英寸）")
    p.add_argument("--grid", action="store_true", help="画出栅格线")
    p.add_argument("--ids", action="store_true", help="在 agent 上标出 id")
    p.add_argument("--overlays", nargs="*", default=["waypoints"], choices=list(OVERLAYS),
                   help="要画的可选图层")
    args = p.parse_args()

    scene = load_log(args.log)
    print(f"读取 {len(scene.tracks)} 个 agent，{scene.n_steps} 步，timestep = {scene.timestep}")
    print("summary:", scene.summary)
    extra = sorted(set().union(*(tr.extras.keys() for tr in scene.tracks)))
    if extra:
        print("日志里的额外字段（可以写 overlay 来画）:", extra)

    if args.out and not args.out.endswith(".png"):
        matplotlib.use("Agg")
    fig, update, n = build(scene, args)

    if args.frame is not None:
        update(min(args.frame, n - 1))
        fig.savefig(args.out or "frame.png", dpi=150, bbox_inches="tight")
        print("已保存", args.out or "frame.png")
        return

    frames = list(range(0, n, args.stride))
    if frames[-1] != n - 1:
        frames.append(n - 1)
    anim = animation.FuncAnimation(fig, update, frames=frames, interval=1000 / args.fps, blit=False)
    if args.out:
        if args.out.endswith(".gif"):
            anim.save(args.out, writer=animation.PillowWriter(fps=args.fps), dpi=80)
        else:
            anim.save(args.out, writer=animation.FFMpegWriter(fps=args.fps), dpi=120)
        print("已保存", args.out)
    else:
        plt.show()


if __name__ == "__main__":
    main()
