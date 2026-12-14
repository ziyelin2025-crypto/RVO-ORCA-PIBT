#!/usr/bin/env python3
"""
跑实验并整理结果。两种用法：

一、单次实验（single）：跑一个任务文件，自动把日志移到 results/，自动生成可交互的 HTML 页面
    python3 tools/run.py single task_examples/corridor/corridor_4_pibt.xml
    python3 tools/run.py single task_examples/corridor/corridor_4_pibt.xml --steps 3000 --mp4     # 另外再出一个 mp4
    python3 tools/run.py single task_examples/corridor/corridor_4_pibt.xml --format both      # html 和 mp4 都要

    文件放在哪里：
      task_examples/<实验类型>/<任务名>.xml                 ← 任务（输入）
      results/<实验类型>/<任务名>_<N>_log.xml               ← 每一步的轨迹（输出）
      results/<实验类型>/<任务名>_<N>.html                  ← 可交互的动画（浏览器打开；--format mp4 则出视频）
      results/<实验类型>/<任务名>_<N>_summary.json          ← 指标（成功率、碰撞、makespan……）
    <实验类型> 就是任务文件所在的那个子文件夹名（上例是 corridor）。
    agent 数 N 默认用任务文件里的全部 agent。

二、连续实验（batch）：按一个实验配置文件，批量“生成场景 → 运行 → 收集指标”
    python3 tools/run.py batch experiments/corridor.json
    python3 tools/run.py batch experiments/corridor.json --jobs 4

    结果：
      task_examples/<实验名>/...xml      ← 自动生成的所有任务
      results/<实验名>/results.csv       ← 每次运行一行：参数 + 指标
      results/<实验名>/config.json       ← 这次用的配置（复盘用）
      results/<实验名>/meta.json         ← git commit、时间等
    配置里 "videos": [...] 列出的组合会额外用日志版程序跑一次并出动画（默认 html，配置里 "video_format" 可改）。

需要的两个程序（第一次用之前编译好）：
    build/single_test       不写日志，跑得快，batch 默认用它
    build_log/single_test   写日志（-DFULL_LOG_FLAG=ON），要出视频时用它
"""

import argparse
import csv
import datetime
import itertools
import json
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor, as_completed

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN_FAST = os.path.join(ROOT, "build", "single_test")
BIN_LOG = os.path.join(ROOT, "build_log", "single_test")


# ----------------------------------------------------------------------------
# 运行一次 single_test，解析输出
# ----------------------------------------------------------------------------
PIBT_RE = re.compile(r"root calls (\d+), total calls (\d+), fallbacks (\d+) \(([\d.]+)% of roots\), "
                     r"max depth (\d+), depth-limit hits (\d+), budget hits (\d+)")


MAPF_RE = re.compile(r"\[MAPF-LNS\] agents (\d+), solved (\w+), initial collisions (\d+), final collisions (\d+), "
                     r"iterations (\d+), soc (\d+), makespan (\d+), init time ([\d.e+-]+) s, total time ([\d.e+-]+) s")


def count_agents(task):
    return int(ET.parse(task).getroot().find("agents").get("number"))


def run_single_test(binary, task, n_agents, steps, timeout):
    """运行 single_test，返回指标字典。超时或出错时 status 字段说明原因。"""
    cmd = [binary, task, str(n_agents), str(steps)]
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return {"status": "timeout"}
    lines = [l for l in p.stdout.strip().splitlines() if l.strip()]
    result = {"status": "ok"}
    # 最后两行：表头 + 数值
    if len(lines) >= 2 and "collisions" in lines[-2]:
        keys = lines[-2].split()
        vals = lines[-1].split()
        for k, v in zip(keys, vals):
            try:
                result[k] = float(v)
            except ValueError:
                result[k] = v
    else:
        result["status"] = "error: " + (p.stdout + p.stderr).strip()[-200:]
    m = PIBT_RE.search(p.stderr)
    if m:
        for k, v in zip(["pibt_root_calls", "pibt_total_calls", "pibt_fallbacks", "pibt_fallback_pct",
                         "pibt_max_depth", "pibt_depth_limit_hits", "pibt_budget_hits"], m.groups()):
            result[k] = float(v)
    m = MAPF_RE.search(p.stderr)
    if m:
        g = m.groups()
        result.update({"mapf_solved": 1.0 if g[1] == "yes" else 0.0,
                       "mapf_init_collisions": float(g[2]), "mapf_final_collisions": float(g[3]),
                       "mapf_iterations": float(g[4]), "mapf_soc": float(g[5]), "mapf_makespan": float(g[6]),
                       "mapf_time": float(g[8])})
    return result


def make_video(log_path, out_base, fmt="html", stride=3):
    """把日志变成动画。fmt：html（可交互网页，默认）/ mp4 / both。返回生成的文件列表。"""
    outs = []
    if fmt in ("html", "both"):
        sys.path.insert(0, os.path.join(ROOT, "tools"))
        from viz_html import write_html
        # html 每一帧都保留（拖动时间轴可以看每一步）；只有很长的日志才隔帧
        n_steps = sum(1 for _ in open(log_path, encoding="utf-8") if "<step " in _) // max(1, count_log_agents(log_path))
        html_stride = 1 if n_steps <= 6000 else max(1, n_steps // 6000)
        outs.append(write_html(log_path, out_base + ".html", stride=html_stride))
    if fmt in ("mp4", "both"):
        cmd = [sys.executable, os.path.join(ROOT, "tools", "visualize.py"), log_path, "-o", out_base + ".mp4",
               "--ids", "--trail", "40", "--stride", str(stride)]
        subprocess.run(cmd, capture_output=True, text=True)
        outs.append(out_base + ".mp4")
    return outs


def count_log_agents(log_path):
    log = ET.parse(log_path).getroot().find("log")
    return len(log.findall("agent")) if log is not None else 1


def results_dir_for(task):
    """task_examples/<类型>/xxx.xml → results/<类型>/"""
    rel = os.path.relpath(os.path.abspath(task), os.path.join(ROOT, "task_examples"))
    sub = os.path.dirname(rel) if not rel.startswith("..") else "misc"
    d = os.path.join(ROOT, "results", sub or "misc")
    os.makedirs(d, exist_ok=True)
    return d


def run_with_log(task, n_agents, steps, timeout, video=True, fmt="html", stride=3):
    """用日志版程序跑一次：日志和视频都放进 results/<类型>/"""
    if not os.path.exists(BIN_LOG):
        sys.exit(f"找不到 {BIN_LOG}：先在 build_log 里用 -DFULL_LOG_FLAG=ON 编译")
    res = run_single_test(BIN_LOG, task, n_agents, steps, timeout)
    base = os.path.splitext(os.path.basename(task))[0]
    out_dir = results_dir_for(task)
    # single_test 把日志写在任务文件旁边：<任务名>_<N>_log.xml，把它移到 results/
    src_log = os.path.splitext(task)[0] + f"_{n_agents}_log.xml"
    dst_log = os.path.join(out_dir, f"{base}_{n_agents}_log.xml")
    if os.path.exists(src_log):
        shutil.move(src_log, dst_log)
        res["log"] = os.path.relpath(dst_log, ROOT)
        if video:
            outs = make_video(dst_log, os.path.join(out_dir, f"{base}_{n_agents}"), fmt, stride)
            res["video"] = [os.path.relpath(o, ROOT) for o in outs]
    return res, out_dir, base


# ----------------------------------------------------------------------------
# single
# ----------------------------------------------------------------------------
def cmd_single(args):
    task = args.task
    n = args.agents or count_agents(task)
    res, out_dir, base = run_with_log(task, n, args.steps, args.timeout, video=not args.no_video,
                                      fmt=args.format, stride=args.stride)
    res["task"] = os.path.relpath(os.path.abspath(task), ROOT)
    res["agents"] = n
    res["steps_limit"] = args.steps
    res["time"] = datetime.datetime.now().isoformat(timespec="seconds")
    res["git_commit"] = git_commit()
    summary_path = os.path.join(out_dir, f"{base}_{n}_summary.json")
    with open(summary_path, "w") as f:
        json.dump(res, f, indent=2, ensure_ascii=False)
    show = {k: res[k] for k in ["status", "success_rate", "collisions", "collisions_obs", "makespan", "flow_time",
                                "run_time", "pibt_fallback_pct", "pibt_max_depth"] if k in res}
    print(json.dumps(show, ensure_ascii=False))
    print("结果在：", os.path.relpath(out_dir, ROOT))


# ----------------------------------------------------------------------------
# batch
# ----------------------------------------------------------------------------
def git_commit():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True).stdout.strip()
    except Exception:
        return ""


def task_name(prefix, params):
    parts = [prefix] + [f"{k}{v}" for k, v in params.items()]
    return "_".join(str(p).replace("-", "").replace(".", "p") for p in parts)


def cmd_batch(args):
    with open(args.config) as f:
        cfg = json.load(f)
    name = cfg["name"]
    gen = os.path.join(ROOT, cfg["generator"])
    fixed = cfg.get("fixed", {})
    grid = cfg["grid"]
    steps = cfg.get("steps", 3000)
    timeout = cfg.get("timeout", 600)
    videos = cfg.get("videos", [])

    task_dir = os.path.join(ROOT, "task_examples", name)
    out_dir = os.path.join(ROOT, "results", name)
    os.makedirs(task_dir, exist_ok=True)
    os.makedirs(out_dir, exist_ok=True)
    shutil.copy(args.config, os.path.join(out_dir, "config.json"))
    with open(os.path.join(out_dir, "meta.json"), "w") as f:
        json.dump({"git_commit": git_commit(), "start": datetime.datetime.now().isoformat(timespec="seconds"),
                   "jobs": args.jobs}, f, indent=2)

    if not os.path.exists(BIN_FAST):
        sys.exit(f"找不到 {BIN_FAST}：先在 build 里编译（不带 FULL_LOG）")

    # 1. 生成所有任务
    keys = list(grid.keys())
    runs = []
    for combo in itertools.product(*[grid[k] for k in keys]):
        params = dict(zip(keys, combo))
        tname = task_name(name, params)
        task = os.path.join(task_dir, tname + ".xml")
        gen_args = [sys.executable, gen, "-o", task]
        for k, v in {**fixed, **params}.items():
            gen_args += [f"--{k}", str(v)]
        g = subprocess.run(gen_args, capture_output=True, text=True)
        if g.returncode != 0:
            print("[skip] 生成失败", params, g.stdout.strip()[-120:], g.stderr.strip()[-120:])
            continue
        runs.append((params, task))
    print(f"生成了 {len(runs)} 个任务，开始运行（并行 {args.jobs}）……")

    # 2. 并行运行（不写日志，快）
    csv_path = os.path.join(out_dir, "results.csv")
    rows = []

    def work(params, task):
        res = run_single_test(BIN_FAST, task, count_agents(task), steps, timeout)
        return {**params, "agents": count_agents(task), "task": os.path.relpath(task, ROOT), **res}

    with ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = [ex.submit(work, p, t) for p, t in runs]
        for i, fu in enumerate(as_completed(futs), 1):
            row = fu.result()
            rows.append(row)
            print(f"[{i}/{len(runs)}] " + " ".join(f"{k}={row[k]}" for k in keys) +
                  f" | success {row.get('success_rate', '-')}% collisions {row.get('collisions', '-')} "
                  f"makespan {row.get('makespan', '-')} {row['status']}")

    fields = []
    for r in rows:
        for k in r:
            if k not in fields:
                fields.append(k)
    rows.sort(key=lambda r: [str(r.get(k)) for k in keys])
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print("结果表：", os.path.relpath(csv_path, ROOT))

    # 3. 需要视频的组合：用日志版再跑一次
    for want in videos:
        for params, task in runs:
            if all(str(params.get(k)) == str(v) for k, v in want.items()):
                res, d, base = run_with_log(task, count_agents(task), steps, timeout, video=True,
                                            fmt=cfg.get("video_format", "html"))
                print("视频：", res.get("video", "（失败）"))


def main():
    p = argparse.ArgumentParser(description="跑实验并整理结果")
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("single", help="跑一个任务文件，自动整理日志、出视频")
    s.add_argument("task")
    s.add_argument("--agents", type=int, help="agent 数（默认 = 任务文件里的全部）")
    s.add_argument("--steps", type=int, default=3000, help="最大步数")
    s.add_argument("--timeout", type=int, default=1800, help="超时秒数")
    s.add_argument("--format", default="html", choices=["html", "mp4", "both"], help="动画格式（默认 html）")
    s.add_argument("--stride", type=int, default=3, help="mp4 每隔几步画一帧（html 每一步都保留）")
    s.add_argument("--no-video", action="store_true")
    s.set_defaults(func=cmd_single)

    b = sub.add_parser("batch", help="按配置文件批量生成、运行、收集结果")
    b.add_argument("config")
    b.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1),
                   help="同时跑几个（注意：并行会让 run_time 偏大，比较运行时间时用 --jobs 1）")
    b.set_defaults(func=cmd_batch)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
