#!/usr/bin/env python3
"""
从 results/<实验名>/results.csv 画对比图（多个随机种子会自动取平均，并画出范围）。

用法：
    python3 tools/plot_results.py results/corridor/results.csv --x per-side --y success_rate --group type
    python3 tools/plot_results.py results/corridor/results.csv --x per-side --y makespan collisions --group type

图存在 csv 同一个文件夹里：<y>_vs_<x>.png
"""

import argparse
import csv
import os
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

LABELS = {"success_rate": "Success rate (%)", "makespan": "Makespan (s)", "flow_time": "Flowtime (s)",
          "collisions": "Collisions (pair-steps)", "run_time": "Runtime (s)",
          "pibt_fallback_pct": "Fallback (% of roots)", "pibt_max_depth": "Max recursion depth"}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("csv")
    p.add_argument("--x", required=True, help="横轴参数名（csv 里的列）")
    p.add_argument("--y", nargs="+", required=True, help="纵轴指标，可以给多个，每个一张图")
    p.add_argument("--group", default="type", help="按哪一列分成不同的线（默认按算法 type）")
    args = p.parse_args()

    with open(args.csv) as f:
        rows = [r for r in csv.DictReader(f) if r.get("status") == "ok"]
    out_dir = os.path.dirname(os.path.abspath(args.csv))

    for y in args.y:
        data = defaultdict(lambda: defaultdict(list))   # group -> x -> [values]
        for r in rows:
            if r.get(y) in (None, ""):
                continue
            data[r[args.group]][float(r[args.x])].append(float(r[y]))
        fig, ax = plt.subplots(figsize=(6, 4))
        for g, xs in sorted(data.items()):
            xv = sorted(xs)
            mean = [sum(xs[x]) / len(xs[x]) for x in xv]
            lo = [min(xs[x]) for x in xv]
            hi = [max(xs[x]) for x in xv]
            ax.plot(xv, mean, marker="o", label=g)
            if any(len(xs[x]) > 1 for x in xv):
                ax.fill_between(xv, lo, hi, alpha=0.15)
        ax.set_xlabel(args.x)
        ax.set_ylabel(LABELS.get(y, y))
        ax.grid(alpha=0.3)
        ax.legend()
        fig.tight_layout()
        path = os.path.join(out_dir, f"{y}_vs_{args.x}.png")
        fig.savefig(path, dpi=150)
        print("已保存", os.path.relpath(path))


if __name__ == "__main__":
    main()
