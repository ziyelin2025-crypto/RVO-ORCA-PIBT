#!/usr/bin/env python3
"""
把 ORCA-algorithm 的 XML 日志做成一个可交互的 HTML 页面（单个文件，双击就能在浏览器里打开）。
页面上的文字全部是英文。

用法：
    python3 tools/viz_html.py results/corridor/xxx_8_log.xml                 # 输出 xxx_8.html（和日志同一个文件夹）
    python3 tools/viz_html.py LOG.xml -o out.html --stride 2                # 每 2 步取一帧，文件更小

页面功能：
  - 播放 / 暂停 / 单步 / 拖动时间轴 / 调速
  - 显示或隐藏：轨迹尾巴、路点连线、目标、编号、栅格、安全余量、继承箭头
  - 颜色方案：按 agent、按优先级、按“速度是怎么决定的”（root / pushed / group / fallback）
  - 边框：红色 = 碰撞，绿色 = 继承了优先级（被推）
  - 点击 agent 查看详情：位置、速度、离目标距离、优先级、被谁推、用的 α
  - 底部时间线：到达人数、被推人数、碰撞数随时间变化，点击可跳转
  - PIBT-RVO 专有的信息（优先级、继承关系等）只在 type = pibt-rvo 的日志里出现；其他算法的日志也能看，只是这些部分会隐藏
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import visualize as V   # 复用 visualize.py 的日志读取

import xml.etree.ElementTree as ET


def build_data(log_path, stride):
    scene = V.load_log(log_path)
    n = scene.n_steps
    frames = list(range(0, n, stride))
    if frames[-1] != n - 1:
        frames.append(n - 1)

    root = ET.parse(log_path).getroot()
    dp = root.find("agents").find("default_parameters")
    reps = float(dp.get("reps", 0.0)) if dp is not None else 0.0
    max_speed = float(dp.get("movespeed", 1.0)) if dp is not None else 1.0

    def r3(x):
        return round(float(x), 3)

    agents = []
    have_pibt = False
    for tr in scene.tracks:
        pos = V.pad_to(tr.pos, n)
        wp = V.pad_to(tr.waypoint, n) if tr.waypoint is not None else None
        ex = {k: V.pad_to(v, n) for k, v in tr.extras.items()}
        a = {
            "id": tr.agent_id,
            "r": tr.radius,
            "goal": [r3(tr.goal[0]), r3(tr.goal[1])],
            "found": tr.path_found,
            "x": [r3(pos[k][0]) for k in frames],
            "y": [r3(pos[k][1]) for k in frames],
        }
        if wp is not None:
            a["wx"] = [r3(wp[k][0]) for k in frames]
            a["wy"] = [r3(wp[k][1]) for k in frames]
        for key, short in [("priority", "pri"), ("parent", "par"), ("how", "how"), ("alpha", "alpha")]:
            if key in ex:
                have_pibt = True
                a[short] = [r3(ex[key][k]) if key != "parent" and key != "how" else int(float(ex[key][k]))
                            for k in frames]
        agents.append(a)

    # 每一帧的统计：到达、碰撞、被推、组员、fallback、最长推动链
    ids = [a["id"] for a in agents]
    idx = {aid: i for i, aid in enumerate(ids)}
    stats = {"atGoal": [], "colliding": [], "pushed": [], "group": [], "fallback": [], "chain": []}
    collisions = []   # 每帧：碰撞的 agent 下标对
    for f in range(len(frames)):
        P = [(a["x"][f], a["y"][f]) for a in agents]
        at_goal = sum(1 for a, p in zip(agents, P) if math.dist(p, a["goal"]) < a["r"])
        pairs = []
        for i in range(len(agents)):
            for j in range(i + 1, len(agents)):
                if math.dist(P[i], P[j]) < agents[i]["r"] + agents[j]["r"] - 1e-6:
                    pairs.append([i, j])
        collisions.append(pairs)
        stats["atGoal"].append(at_goal)
        stats["colliding"].append(len({k for p in pairs for k in p}))
        if have_pibt:
            hows = [a.get("how", [0] * len(frames))[f] for a in agents]
            stats["pushed"].append(sum(1 for h in hows if h == 1))
            stats["group"].append(sum(1 for h in hows if h == 2))
            stats["fallback"].append(sum(1 for h in hows if h == 3))
            # 最长推动链：沿 parent 往上数
            longest = 0
            for a in agents:
                d, cur, seen = 0, a, set()
                while cur.get("par") and cur["par"][f] >= 0 and cur["par"][f] in idx and cur["id"] not in seen:
                    seen.add(cur["id"])
                    d += 1
                    cur = agents[idx[cur["par"][f]]]
                longest = max(longest, d)
            stats["chain"].append(longest)

    grid_rows = ["".join("1" if c else "0" for c in row) for row in scene.grid]
    obstacles = [[[r3(x), r3(y)] for x, y in poly] for poly in scene.obstacles]

    return {
        "meta": {
            "title": os.path.basename(log_path).replace("_log.xml", ""),
            "agentType": scene.agent_type,
            "timestep": scene.timestep,
            "stride": stride,
            "nSteps": n,
            "frames": frames,
            "width": scene.width,
            "height": scene.height,
            "cellsize": scene.cellsize,
            "reps": reps,
            "maxSpeed": max_speed,
            "summary": scene.summary,
            "havePibt": have_pibt,
        },
        "grid": grid_rows,
        "obstacles": obstacles,
        "agents": agents,
        "stats": stats,
        "collisions": collisions,
    }


HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__ · Run Viewer</title>
<style>
  :root {
    --bg: #f6f7f9; --panel: #ffffff; --ink: #1d2330; --muted: #6b7385; --line: #e3e6ec;
    --accent: #2f6fed; --root: #3b6fd8; --pushed: #2fa84f; --group: #e0a024; --fallback: #8e5bd6;
    --collide: #e5484d;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font: 13px/1.45 -apple-system, "Segoe UI", Roboto, Helvetica, Arial, sans-serif; color: var(--ink); background: var(--bg); }
  header { display: flex; align-items: center; gap: 12px; padding: 12px 20px; background: var(--panel); border-bottom: 1px solid var(--line); }
  header h1 { font-size: 16px; margin: 0; font-weight: 650; }
  .badge { padding: 2px 8px; border-radius: 999px; background: #eef2fd; color: var(--accent); font-weight: 600; font-size: 12px; }
  .sub { color: var(--muted); }
  main { display: grid; grid-template-columns: minmax(0, 1fr) 320px; gap: 16px; padding: 16px 20px; }
  .card { background: var(--panel); border: 1px solid var(--line); border-radius: 10px; }
  .card h2 { font-size: 12px; text-transform: uppercase; letter-spacing: .06em; color: var(--muted); margin: 0; padding: 12px 14px 6px; font-weight: 600; }
  .card .body { padding: 4px 14px 12px; }
  #stage { position: relative; }
  #view { display: block; width: 100%; border-radius: 10px 10px 0 0; background: #fff; cursor: crosshair; }
  .controls { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; padding: 10px 12px; border-top: 1px solid var(--line); }
  button, select { font: inherit; border: 1px solid var(--line); background: #fff; border-radius: 7px; padding: 5px 10px; cursor: pointer; color: var(--ink); }
  button:hover, select:hover { border-color: #c5cad4; }
  button.primary { background: var(--accent); color: #fff; border-color: var(--accent); min-width: 72px; }
  #slider { flex: 1; min-width: 160px; accent-color: var(--accent); }
  .clock { font-variant-numeric: tabular-nums; color: var(--muted); min-width: 170px; text-align: right; }
  .toggles { display: flex; flex-wrap: wrap; gap: 6px 14px; padding: 8px 12px 12px; border-top: 1px solid var(--line); color: var(--muted); }
  .toggles label { display: inline-flex; gap: 5px; align-items: center; cursor: pointer; }
  .kv { display: grid; grid-template-columns: 1fr auto; gap: 4px 12px; }
  .kv div:nth-child(odd) { color: var(--muted); }
  .kv div:nth-child(even) { font-variant-numeric: tabular-nums; font-weight: 600; text-align: right; }
  .big { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .big .m { background: var(--bg); border-radius: 8px; padding: 8px; }
  .big .m b { display: block; font-size: 18px; font-variant-numeric: tabular-nums; }
  .big .m span { color: var(--muted); font-size: 11px; }
  .legend { display: grid; gap: 6px; }
  .legend .row { display: flex; align-items: center; gap: 8px; color: var(--muted); }
  .sw { width: 14px; height: 14px; border-radius: 50%; flex: none; }
  .ring { background: #fff; }
  #timeline { display: block; width: 100%; height: 120px; cursor: pointer; }
  .tl-legend { display: flex; gap: 14px; padding: 0 14px 10px; color: var(--muted); flex-wrap: wrap; }
  .tl-legend i { display: inline-block; width: 12px; height: 3px; border-radius: 2px; margin-right: 5px; vertical-align: middle; }
  .hint { color: var(--muted); font-size: 12px; }
  .hidden { display: none !important; }
  #tip { position: absolute; pointer-events: none; background: rgba(29,35,48,.92); color: #fff; padding: 6px 8px; border-radius: 6px; font-size: 12px; white-space: nowrap; transform: translate(10px, 10px); }
  @media (max-width: 980px) { main { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<header>
  <h1 id="title"></h1>
  <span class="badge" id="type"></span>
  <span class="sub" id="subtitle"></span>
</header>

<main>
  <section>
    <div class="card" id="stage">
      <canvas id="view"></canvas>
      <div id="tip" class="hidden"></div>
      <div class="controls">
        <button id="first" title="First step (Home)">⏮</button>
        <button id="back" title="Step back (←, Shift+← for 10)">◀</button>
        <button id="play" class="primary" title="Play / pause (Space)">Play</button>
        <button id="fwd" title="Step forward (→, Shift+→ for 10)">▶</button>
        <button id="last" title="Last step (End)">⏭</button>
        <select id="speed" title="Playback speed">
          <option value="0.25">0.25×</option><option value="0.5">0.5×</option>
          <option value="1" selected>1×</option><option value="2">2×</option>
          <option value="4">4×</option><option value="8">8×</option><option value="16">16×</option>
        </select>
        <input id="slider" type="range" min="0" value="0">
        <span class="clock" id="clock"></span>
      </div>
      <div class="toggles">
        <label>Color by
          <select id="colorBy">
            <option value="agent">Agent</option>
            <option value="team">Direction</option>
            <option value="priority" class="pibt">Priority</option>
            <option value="how" class="pibt">Decision type</option>
          </select>
        </label>
        <label><input type="checkbox" id="tTrails" checked> Trails</label>
        <label><input type="checkbox" id="tWaypoints" checked> Waypoints</label>
        <label><input type="checkbox" id="tGoals" checked> Goals</label>
        <label><input type="checkbox" id="tIds" checked> IDs</label>
        <label><input type="checkbox" id="tMargin"> Safety margin</label>
        <label><input type="checkbox" id="tGrid"> Grid</label>
        <label class="pibt"><input type="checkbox" id="tArrows" checked> Push arrows</label>
      </div>
    </div>

    <div class="card" style="margin-top:16px">
      <h2>Timeline</h2>
      <canvas id="timeline"></canvas>
      <div class="tl-legend" id="tlLegend"></div>
    </div>
  </section>

  <aside style="display:grid; gap:16px; align-content:start">
    <div class="card">
      <h2>Run summary</h2>
      <div class="body big" id="summary"></div>
    </div>
    <div class="card">
      <h2>This step</h2>
      <div class="body kv" id="now"></div>
    </div>
    <div class="card">
      <h2>Selected agent</h2>
      <div class="body" id="sel"><span class="hint">Click an agent on the map to inspect it.</span></div>
    </div>
    <div class="card">
      <h2>Legend</h2>
      <div class="body legend" id="legend"></div>
    </div>
    <div class="card">
      <h2>Keyboard</h2>
      <div class="body hint">Space: play / pause · ← →: step · Shift + ← →: 10 steps · Home / End: jump · Esc: clear selection</div>
    </div>
  </aside>
</main>

<script id="data" type="application/json">__DATA__</script>
<script>
"use strict";
const D = JSON.parse(document.getElementById("data").textContent);
const M = D.meta, A = D.agents, S = D.stats, NF = M.frames.length;
const W = M.width * M.cellsize, H = M.height * M.cellsize;
const HOW = ["Root", "Pushed", "Group", "Fallback"];
const HOWC = ["--root", "--pushed", "--group", "--fallback"].map(v => getComputedStyle(document.documentElement).getPropertyValue(v).trim());
const RED = getComputedStyle(document.documentElement).getPropertyValue("--collide").trim();
const GREEN = HOWC[1];

const $ = id => document.getElementById(id);
const view = $("view"), ctx = view.getContext("2d");
const tl = $("timeline"), tctx = tl.getContext("2d");
let frame = 0, playing = false, selected = -1, lastT = 0, acc = 0;

// ---------- header ----------
$("title").textContent = M.title;
$("type").textContent = M.agentType;
$("subtitle").textContent = `${A.length} agents · ${M.width}×${M.height} map · Δt = ${M.timestep} s` + (M.stride > 1 ? ` · every ${M.stride} steps` : "");
document.title = `${M.title} · Run Viewer`;
if (!M.havePibt) document.querySelectorAll(".pibt").forEach(e => e.classList.add("hidden"));
$("slider").max = NF - 1;

// ---------- colors ----------
const palette = ["#3b6fd8","#e5484d","#2fa84f","#e0a024","#8e5bd6","#12a5a5","#d6577e","#6b8e23","#c46a2b","#5b6bd6","#2c9dd6","#a83279","#7a7f2a","#d68f2c","#3fa37a","#9a5cc6","#c93f3f","#4f84c4"];
function agentColor(i) { return palette[i % palette.length]; }
function teamColor(i) {
  const a = A[i], dx = a.goal[0] - a.x[0], dy = a.goal[1] - a.y[0];
  const ang = Math.atan2(dy, dx);
  return `hsl(${Math.round(((ang + Math.PI) / (2 * Math.PI)) * 360)}, 62%, 50%)`;
}
function viridis(t) {
  t = Math.max(0, Math.min(1, t));
  const c = [[68,1,84],[59,82,139],[33,145,140],[94,201,98],[253,231,37]];
  const s = t * (c.length - 1), k = Math.min(c.length - 2, Math.floor(s)), f = s - k;
  const m = c[k].map((v, j) => Math.round(v + (c[k + 1][j] - v) * f));
  return `rgb(${m[0]},${m[1]},${m[2]})`;
}
function fillColor(i, f) {
  const mode = $("colorBy").value;
  if (mode === "team") return teamColor(i);
  if (mode === "priority" && A[i].pri) {
    const ps = A.map(a => a.pri[f]); const lo = Math.min(...ps), hi = Math.max(...ps);
    return viridis(hi > lo ? (A[i].pri[f] - lo) / (hi - lo) : 0.5);
  }
  if (mode === "how" && A[i].how) return HOWC[A[i].how[f]] || "#999";
  return agentColor(i);
}

// ---------- canvas sizing ----------
let scale = 1, ox = 0, oy = 0;
function resize() {
  const cssW = view.parentElement.clientWidth;
  const maxH = Math.max(320, window.innerHeight - 260);
  const s = Math.min(cssW / W, maxH / H);
  const cssH = H * s;
  const dpr = window.devicePixelRatio || 1;
  view.style.height = cssH + "px";
  view.width = Math.round(cssW * dpr); view.height = Math.round(cssH * dpr);
  scale = s * dpr; ox = (view.width - W * scale) / 2; oy = 0;
  tl.width = Math.round(tl.clientWidth * dpr); tl.height = Math.round(120 * dpr);
  staticLayer = null; draw();
}
const X = x => ox + x * scale, Y = y => oy + (H - y) * scale;

// ---------- static layer (map) ----------
let staticLayer = null;
function buildStatic() {
  const c = document.createElement("canvas"); c.width = view.width; c.height = view.height;
  const g = c.getContext("2d");
  g.fillStyle = "#fff"; g.fillRect(0, 0, c.width, c.height);
  const cs = M.cellsize;
  g.fillStyle = "#d9dde5";
  D.grid.forEach((row, i) => { for (let j = 0; j < row.length; j++) if (row[j] === "1") g.fillRect(X(j * cs), Y((M.height - i) * cs), cs * scale + 0.5, cs * scale + 0.5); });
  for (const poly of D.obstacles) {
    let area = 0; for (let k = 0; k < poly.length; k++) { const p = poly[k], q = poly[(k + 1) % poly.length]; area += p[0] * q[1] - q[0] * p[1]; }
    g.beginPath(); poly.forEach((p, k) => k ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))); g.closePath();
    if (area < 0) { g.strokeStyle = "#5b6272"; g.lineWidth = 2; g.stroke(); }
    else { g.fillStyle = "#9aa1ae"; g.fill(); g.strokeStyle = "#6f7685"; g.lineWidth = 1; g.stroke(); }
  }
  return c;
}
function drawGrid() {
  ctx.strokeStyle = "rgba(0,0,0,.06)"; ctx.lineWidth = 1;
  for (let x = 0; x <= W + 1e-9; x += M.cellsize) { ctx.beginPath(); ctx.moveTo(X(x), Y(0)); ctx.lineTo(X(x), Y(H)); ctx.stroke(); }
  for (let y = 0; y <= H + 1e-9; y += M.cellsize) { ctx.beginPath(); ctx.moveTo(X(0), Y(y)); ctx.lineTo(X(W), Y(y)); ctx.stroke(); }
}
function arrow(x1, y1, x2, y2, color, w) {
  const dx = x2 - x1, dy = y2 - y1, L = Math.hypot(dx, dy); if (L < 1) return;
  const ux = dx / L, uy = dy / L, h = Math.min(10 * (window.devicePixelRatio || 1), L * 0.4);
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = w;
  ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2 - ux * h, y2 - uy * h); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(x2, y2); ctx.lineTo(x2 - ux * h - uy * h * 0.5, y2 - uy * h + ux * h * 0.5); ctx.lineTo(x2 - ux * h + uy * h * 0.5, y2 - uy * h - ux * h * 0.5); ctx.closePath(); ctx.fill();
}

// ---------- main draw ----------
function draw() {
  if (!staticLayer) staticLayer = buildStatic();
  ctx.drawImage(staticLayer, 0, 0);
  if ($("tGrid").checked) drawGrid();
  const f = frame, dpr = window.devicePixelRatio || 1;
  const colliding = new Set(); D.collisions[f].forEach(p => { colliding.add(p[0]); colliding.add(p[1]); });

  if ($("tGoals").checked) A.forEach((a, i) => {
    const gx = X(a.goal[0]), gy = Y(a.goal[1]), s = Math.max(3, a.r * scale * 0.55);
    ctx.strokeStyle = agentColor(i); ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.moveTo(gx - s, gy - s); ctx.lineTo(gx + s, gy + s); ctx.moveTo(gx + s, gy - s); ctx.lineTo(gx - s, gy + s); ctx.stroke();
  });
  if ($("tTrails").checked) A.forEach((a, i) => {
    const lo = Math.max(0, f - Math.round(40 / M.stride));
    ctx.strokeStyle = fillColor(i, f); ctx.globalAlpha = 0.45; ctx.lineWidth = 1.5 * dpr;
    ctx.beginPath(); for (let k = lo; k <= f; k++) k === lo ? ctx.moveTo(X(a.x[k]), Y(a.y[k])) : ctx.lineTo(X(a.x[k]), Y(a.y[k])); ctx.stroke();
    ctx.globalAlpha = 1;
  });
  if ($("tWaypoints").checked) A.forEach((a, i) => {
    if (!a.wx) return;
    ctx.setLineDash([4 * dpr, 4 * dpr]); ctx.strokeStyle = agentColor(i); ctx.globalAlpha = 0.6; ctx.lineWidth = 1 * dpr;
    ctx.beginPath(); ctx.moveTo(X(a.x[f]), Y(a.y[f])); ctx.lineTo(X(a.wx[f]), Y(a.wy[f])); ctx.stroke();
    ctx.setLineDash([]); ctx.globalAlpha = 1;
  });
  if ($("tMargin").checked) A.forEach(a => {
    ctx.setLineDash([3 * dpr, 3 * dpr]); ctx.strokeStyle = "rgba(0,0,0,.25)"; ctx.lineWidth = 1 * dpr;
    ctx.beginPath(); ctx.arc(X(a.x[f]), Y(a.y[f]), (a.r + M.reps) * scale, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
  });
  // agents
  A.forEach((a, i) => {
    const cx = X(a.x[f]), cy = Y(a.y[f]), rr = a.r * scale;
    ctx.beginPath(); ctx.arc(cx, cy, rr, 0, 2 * Math.PI); ctx.fillStyle = fillColor(i, f); ctx.fill();
    const pushed = a.how && a.how[f] === 1;
    if (colliding.has(i)) { ctx.strokeStyle = RED; ctx.lineWidth = 3 * dpr; }
    else if (pushed) { ctx.strokeStyle = GREEN; ctx.lineWidth = 3 * dpr; }
    else { ctx.strokeStyle = "rgba(0,0,0,.55)"; ctx.lineWidth = 1 * dpr; }
    ctx.stroke();
    if (i === selected) { ctx.beginPath(); ctx.arc(cx, cy, rr + 5 * dpr, 0, 2 * Math.PI); ctx.strokeStyle = "#1d2330"; ctx.lineWidth = 1.5 * dpr; ctx.setLineDash([3 * dpr, 2 * dpr]); ctx.stroke(); ctx.setLineDash([]); }
    if ($("tIds").checked && rr > 6) { ctx.fillStyle = "#fff"; ctx.font = `${Math.max(9, rr * 0.9)}px sans-serif`; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText(a.id, cx, cy + 0.5); }
  });
  // push arrows: from the agent who pushed to the agent being pushed
  if (M.havePibt && $("tArrows").checked) {
    const byId = {}; A.forEach((a, i) => byId[a.id] = i);
    A.forEach(a => {
      if (!a.par || a.par[f] < 0 || !(a.par[f] in byId)) return;
      const p = A[byId[a.par[f]]];
      const x1 = X(p.x[f]), y1 = Y(p.y[f]), x2 = X(a.x[f]), y2 = Y(a.y[f]);
      const L = Math.hypot(x2 - x1, y2 - y1); if (L < 1) return;
      const ux = (x2 - x1) / L, uy = (y2 - y1) / L, r1 = p.r * scale + 2, r2 = a.r * scale + 3;
      arrow(x1 + ux * r1, y1 + uy * r1, x2 - ux * r2, y2 - uy * r2, GREEN, 2.5 * dpr);
    });
  }
  updatePanels(); drawTimeline();
}

// ---------- panels ----------
function fmt(v, d = 1) { return (v === undefined || v === null || Number.isNaN(v)) ? "–" : (typeof v === "number" ? v.toFixed(d) : v); }
function buildSummary() {
  const s = M.summary, cells = [
    ["Success", fmt(s.successrate ?? s.success_rate, 0) + "%"], ["Makespan", fmt(s.makespan) + " s"], ["Flowtime", fmt(s.flowtime ?? s.flow_time, 0) + " s"],
    ["Collisions", fmt(s.collisions, 0)], ["Obstacle hits", fmt(s.collisionsobst ?? s.collisions_obs, 0)], ["Runtime", fmt(s.runtime ?? s.run_time, 2) + " s"],
  ];
  $("summary").innerHTML = cells.map(c => `<div class="m"><b>${c[1]}</b><span>${c[0]}</span></div>`).join("");
}
function updatePanels() {
  const f = frame, step = M.frames[f];
  $("clock").textContent = `t = ${(step * M.timestep).toFixed(1)} s · step ${step} / ${M.nSteps - 1}`;
  $("slider").value = f;
  const rows = [["Agents at goal", `${S.atGoal[f]} / ${A.length}`], ["Agents colliding", S.colliding[f]]];
  if (M.havePibt) rows.push(["Pushed (inherited priority)", S.pushed[f]], ["Decided as group member", S.group[f]], ["Fallback", S.fallback[f]], ["Longest push chain", S.chain[f]]);
  $("now").innerHTML = rows.map(r => `<div>${r[0]}</div><div>${r[1]}</div>`).join("");
  if (selected >= 0) {
    const a = A[selected], x = a.x[f], y = a.y[f];
    const nf = Math.min(NF - 1, f + 1), dt = (M.frames[nf] - M.frames[f]) * M.timestep;
    const sp = dt > 0 ? Math.hypot(a.x[nf] - x, a.y[nf] - y) / dt : 0;
    const dg = Math.hypot(a.goal[0] - x, a.goal[1] - y);
    const r = [["ID", a.id], ["Position", `(${x.toFixed(2)}, ${y.toFixed(2)})`], ["Speed", sp.toFixed(2) + " m/s"], ["Distance to goal", dg.toFixed(2) + " m"],
               ["Status", dg < a.r ? "At goal" : "Moving"]];
    if (a.pri) r.push(["Priority", a.pri[f].toFixed(2)], ["Decision type", HOW[a.how[f]] ?? "–"], ["Pushed by", a.par[f] >= 0 ? `Agent ${a.par[f]}` : "–"], ["Share α", a.alpha[f] >= 0 ? a.alpha[f].toFixed(1) : "–"]);
    $("sel").innerHTML = `<div class="kv">${r.map(q => `<div>${q[0]}</div><div>${q[1]}</div>`).join("")}</div>`;
  }
}
function buildLegend() {
  const items = [["ring", "Collision (red border)", RED], ["ring", "Pushed — inherited priority (green border)", GREEN], ["x", "Goal", "#555"]];
  if (M.havePibt) items.push(["arrow", "Push arrow: pusher → pushed", GREEN], ["fill", "Decision: root", HOWC[0]], ["fill", "Decision: pushed", HOWC[1]], ["fill", "Decision: group member", HOWC[2]], ["fill", "Decision: fallback", HOWC[3]]);
  $("legend").innerHTML = items.map(([k, t, c]) => {
    const sw = k === "ring" ? `<span class="sw ring" style="border:3px solid ${c}"></span>` : k === "fill" ? `<span class="sw" style="background:${c}"></span>` :
               k === "arrow" ? `<span style="color:${c};font-weight:700;width:14px">→</span>` : `<span style="color:${c};font-weight:700;width:14px">✕</span>`;
    return `<div class="row">${sw}${t}</div>`;
  }).join("") + (M.havePibt ? `<div class="hint" style="margin-top:4px">“Decision type” colours apply when Color by = Decision type.</div>` : "");
}

// ---------- timeline ----------
const series = [{ key: "atGoal", name: "At goal", color: "#3b6fd8" }, { key: "colliding", name: "Colliding", color: RED }];
if (M.havePibt) series.push({ key: "pushed", name: "Pushed", color: GREEN }, { key: "fallback", name: "Fallback", color: HOWC[3] }, { key: "chain", name: "Longest push chain", color: "#e0a024" });
$("tlLegend").innerHTML = series.map(s => `<span><i style="background:${s.color}"></i>${s.name}</span>`).join("");
function drawTimeline() {
  const w = tl.width, h = tl.height, dpr = window.devicePixelRatio || 1, pad = 8 * dpr;
  tctx.clearRect(0, 0, w, h);
  const maxV = Math.max(1, A.length, ...series.map(s => Math.max(...S[s.key])));
  const xOf = k => pad + (w - 2 * pad) * k / Math.max(1, NF - 1), yOf = v => h - pad - (h - 2 * pad) * v / maxV;
  tctx.strokeStyle = "#e3e6ec"; tctx.lineWidth = 1;
  [0, 0.5, 1].forEach(t => { tctx.beginPath(); tctx.moveTo(pad, yOf(maxV * t)); tctx.lineTo(w - pad, yOf(maxV * t)); tctx.stroke(); });
  for (const s of series) {
    tctx.strokeStyle = s.color; tctx.lineWidth = 1.6 * dpr; tctx.beginPath();
    S[s.key].forEach((v, k) => k ? tctx.lineTo(xOf(k), yOf(v)) : tctx.moveTo(xOf(k), yOf(v))); tctx.stroke();
  }
  tctx.strokeStyle = "#1d2330"; tctx.lineWidth = 1.5 * dpr; tctx.beginPath(); tctx.moveTo(xOf(frame), pad / 2); tctx.lineTo(xOf(frame), h - pad / 2); tctx.stroke();
  tctx.fillStyle = "#6b7385"; tctx.font = `${10 * dpr}px sans-serif`; tctx.textAlign = "left"; tctx.fillText(`max ${maxV}`, pad + 2, pad + 10 * dpr);
}
tl.addEventListener("click", e => {
  const r = tl.getBoundingClientRect(), t = (e.clientX - r.left) / r.width;
  seek(Math.round(t * (NF - 1)));
});

// ---------- interaction ----------
function seek(f) { frame = Math.max(0, Math.min(NF - 1, f)); draw(); }
function setPlaying(p) { playing = p; $("play").textContent = p ? "Pause" : "Play"; if (p) { lastT = performance.now(); acc = 0; requestAnimationFrame(tick); } }
function tick(t) {
  if (!playing) return;
  const sp = parseFloat($("speed").value);
  acc += (t - lastT) / 1000 * sp; lastT = t;
  const per = M.timestep * M.stride;           // simulated seconds per frame
  if (acc >= per) { const adv = Math.floor(acc / per); acc -= adv * per; if (frame >= NF - 1) { setPlaying(false); return; } seek(frame + adv); }
  requestAnimationFrame(tick);
}
$("play").onclick = () => { if (frame >= NF - 1) frame = 0; setPlaying(!playing); };
$("back").onclick = () => seek(frame - 1); $("fwd").onclick = () => seek(frame + 1);
$("first").onclick = () => seek(0); $("last").onclick = () => seek(NF - 1);
$("slider").oninput = e => seek(parseInt(e.target.value));
["colorBy", "tTrails", "tWaypoints", "tGoals", "tIds", "tMargin", "tGrid", "tArrows"].forEach(id => $(id).addEventListener("change", draw));
document.addEventListener("keydown", e => {
  if (e.target.tagName === "SELECT" || e.target.tagName === "INPUT" && e.target.type !== "checkbox" && e.target.type !== "range") return;
  const n = e.shiftKey ? 10 : 1;
  if (e.key === " ") { e.preventDefault(); $("play").click(); }
  else if (e.key === "ArrowRight") { e.preventDefault(); seek(frame + n); }
  else if (e.key === "ArrowLeft") { e.preventDefault(); seek(frame - n); }
  else if (e.key === "Home") seek(0); else if (e.key === "End") seek(NF - 1);
  else if (e.key === "Escape") { selected = -1; $("sel").innerHTML = '<span class="hint">Click an agent on the map to inspect it.</span>'; draw(); }
});
function pick(e) {
  const r = view.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  const px = (e.clientX - r.left) * dpr, py = (e.clientY - r.top) * dpr;
  let best = -1, bd = Infinity;
  A.forEach((a, i) => { const d = Math.hypot(X(a.x[frame]) - px, Y(a.y[frame]) - py); if (d < Math.max(a.r * scale, 8 * dpr) && d < bd) { bd = d; best = i; } });
  return best;
}
view.addEventListener("click", e => { selected = pick(e); if (selected < 0) $("sel").innerHTML = '<span class="hint">Click an agent on the map to inspect it.</span>'; draw(); });
view.addEventListener("mousemove", e => {
  const i = pick(e), tip = $("tip");
  if (i < 0) { tip.classList.add("hidden"); return; }
  const a = A[i], r = view.parentElement.getBoundingClientRect();
  let s = `Agent ${a.id}`;
  if (a.how) s += ` · ${HOW[a.how[frame]]}` + (a.par[frame] >= 0 ? ` by ${a.par[frame]}` : "") + ` · priority ${a.pri[frame].toFixed(1)}`;
  tip.textContent = s; tip.style.left = (e.clientX - r.left) + "px"; tip.style.top = (e.clientY - r.top) + "px"; tip.classList.remove("hidden");
});
view.addEventListener("mouseleave", () => $("tip").classList.add("hidden"));
window.addEventListener("resize", resize);

buildSummary(); buildLegend(); resize();
</script>
</body>
</html>
"""


def write_html(log_path, out_path=None, stride=1):
    """把日志写成 HTML 页面，返回输出路径。run.py 也调用这个函数。"""
    data = build_data(log_path, stride)
    out = out_path or log_path.replace("_log.xml", ".html")
    if out == log_path:
        out = os.path.splitext(log_path)[0] + ".html"
    # 把 JSON 放进 <script type="application/json">：要防止数据里出现 "</script>"
    payload = json.dumps(data, separators=(",", ":")).replace("</", "<\\/")
    html = HTML.replace("__DATA__", payload).replace("__TITLE__", data["meta"]["title"])
    with open(out, "w", encoding="utf-8") as f:
        f.write(html)
    print(f"已保存 {out}（{os.path.getsize(out) / 1e6:.1f} MB，{len(data['meta']['frames'])} 帧）")
    return out


def main():
    p = argparse.ArgumentParser(description="把日志做成可交互的 HTML 页面")
    p.add_argument("log", help="*_log.xml")
    p.add_argument("-o", "--out", help="输出的 .html（默认：和日志同名、同一文件夹）")
    p.add_argument("--stride", type=int, default=1, help="每隔几步取一帧（日志很长时加大，文件会变小）")
    args = p.parse_args()
    write_html(args.log, args.out, args.stride)


if __name__ == "__main__":
    main()
