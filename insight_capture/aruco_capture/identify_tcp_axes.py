#!/usr/bin/env python3
"""identify_tcp_axes.py —— 用手持夹爪录一小段，确定「数据集 TCP 的哪根轴朝前、哪根轴朝上」（算 X 用）

录制方法（采集系统里开始录制；两只手可以在同一段里先后做，也可以分开录）。每只手：
  1. 拿稳不动 2 秒
  2. 沿手指方向（指尖朝向）往前推 10 cm 左右，停 2 秒
  3. 往「上侧鱼眼」那一侧抬 10 cm 左右，停 2 秒
  整个过程尽量只平移、不转动夹爪；另一只手放着别动（或者不在画面里）。
脚本：找出每只手的前两段明显移动（≥ 4 cm）：第一段 = 前，第二段 = 上。把位移换到「开始移动那一刻的 TCP 坐标轴」里，
看最接近哪根轴（±x/±y/±z），打印给 calib_robot_insight9.py 用的 --axes-left / --axes-right。
用法：python3 identify_tcp_axes.py <录制文件夹>
"""
from __future__ import annotations

import json
import sqlite3
import sys
from pathlib import Path

import numpy as np


def segments(t, p, speed_thresh=0.04, min_disp=0.04, still_s=0.3):
    """返回 [(开始下标, 结束下标, 位移向量)]：速度超过阈值的连续段（间隔 < 0.3 s 的合并），
    位移 = 段后 0.3 s 的平均位置 − 段前 0.3 s 的平均位置。"""
    if len(t) < 10:
        return []
    k = 5
    ps = np.array([np.median(p[max(0, i - k // 2): i + k // 2 + 1], axis=0) for i in range(len(p))])
    v = np.r_[0.0, np.linalg.norm(np.diff(ps, axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)]
    moving = v > speed_thresh
    runs, i = [], 0
    while i < len(t):
        if moving[i]:
            j = i
            while j + 1 < len(t) and (moving[j + 1] or (t[j + 1] - t[j] < 0.3 and j + 2 < len(t) and moving[j + 2])):
                j += 1
            runs.append([i, j])
            i = j + 1
        else:
            i += 1
    merged = []
    for r in runs:
        if merged and t[r[0]] - t[merged[-1][1]] < 0.3:
            merged[-1][1] = r[1]
        else:
            merged.append(r)
    out = []
    for a, b in merged:
        before = (t >= t[a] - still_s) & (t < t[a])
        after = (t > t[b]) & (t <= t[b] + still_s)
        if before.sum() < 2 or after.sum() < 2:
            continue
        d = p[after].mean(0) - p[before].mean(0)
        if np.linalg.norm(d) >= min_disp:
            out.append((a, b, d, before))
    return out


def nearest_axis(d_tcp):
    k = int(np.argmax(np.abs(d_tcp)))
    sign = "+" if d_tcp[k] > 0 else "-"
    return f"{sign}{'xyz'[k]}", float(abs(d_tcp[k]))


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    session = Path(sys.argv[1]).expanduser()
    meta = json.loads((session / "session.json").read_text())
    db = sqlite3.connect(f"file:{session / 'capture.sqlite3'}?mode=ro", uri=True)
    rows = db.execute("SELECT t,payload FROM samples WHERE kind='pose' ORDER BY t").fetchall()
    db.close()
    poses = [(r[0], json.loads(r[1])) for r in rows]
    for side, target in meta["config"]["arms"].items():
        good = [(t, np.array(pl[target]["matrix"])) for t, pl in poses if pl.get(target, {}).get("valid")]
        print(f"\n{side}（{target}）：有效追踪 {len(good)} 帧")
        if len(good) < 20:
            print("  有效帧太少，跳过")
            continue
        t = np.array([g[0] for g in good])
        T = np.array([g[1] for g in good])
        segs = segments(t, T[:, :3, 3])
        if len(segs) < 2:
            print(f"  只找到 {len(segs)} 段明显移动（要两段：先往前、再往上，每段 ≥ 4 cm，段与段之间停 2 秒）")
            continue
        names = {}
        for label, (a, b, d, before) in zip(("forward", "up"), segs[:2]):
            R0 = T[before][-1][:3, :3]                         # 开始移动前那一刻的 TCP 朝向
            d_tcp = R0.T @ (d / np.linalg.norm(d))
            ax, c = nearest_axis(d_tcp)
            names[label] = ax
            word = "前（往指尖方向推）" if label == "forward" else "上（往上侧鱼眼那一侧抬）"
            print(f"  {word}：{t[a]:.1f}~{t[b]:.1f}s 移动 {np.linalg.norm(d) * 100:.1f} cm，"
                  f"在 TCP 轴上的方向 {np.round(d_tcp, 2)} → 最接近 {ax}（吻合度 {c:.2f}）")
        cosang = float(segs[0][2] @ segs[1][2] / np.linalg.norm(segs[0][2]) / np.linalg.norm(segs[1][2]))
        print(f"  两段移动的夹角 {np.degrees(np.arccos(np.clip(cosang, -1, 1))):.0f}°（应接近 90°）")
        if names["forward"][-1] == names["up"][-1]:
            print("  ⚠ 前和上落在同一根轴上，说明动作不够干净，重录一次")
            continue
        print(f'  → --axes-{side} "forward={names["forward"]},up={names["up"]}"')
    print("\n吻合度最好在 0.9 以上；明显低的话说明推 / 抬的方向不正，或者过程中夹爪转了，重录一次。")


if __name__ == "__main__":
    main()