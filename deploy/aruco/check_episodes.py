"""列出导出数据集里的每个 episode：来源录制、帧数（其中几帧是插值补的，即 valid.frame 为 false）、
任务名、各子任务的帧数和在原录制里的时间，并核对每路视频的帧数和 episode 帧数是否一致。
LeRobot v3.0 和 v2.1 都能看。

在仓库根目录运行（参数是数据集文件夹名，也可以是容器里的路径；不带参数列出所有数据集）：
  docker compose -f deploy/aruco/compose.yml exec -T aruco-capture python3 - test_1 < deploy/aruco/check_episodes.py
"""
import json
import sys
from pathlib import Path

import cv2
import pyarrow.parquet as pq

ROOT = Path("/app/outputs/lerobot_datasets")


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def frame_count(path):
    if not path.is_file():
        return None
    capture = cv2.VideoCapture(str(path))
    count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    capture.release()
    return count


def runs_of(task_index, times, names):
    """(任务名, 帧数, 起, 止) of consecutive frames with the same prompt."""
    runs = []
    for index, t in zip(task_index, times):
        if not runs or runs[-1][0] != index:
            runs.append([index, 0, t, t])
        runs[-1][1] += 1
        runs[-1][3] = t
    return [(names.get(index, f"task_index {index}"), n, a, b) for index, n, a, b in runs]


def show(episode, session, rows, runs, parent, filled):
    a, b = (runs[0][2], runs[-1][3]) if runs else (0.0, 0.0)
    note = f"（其中插值 {filled} 帧）" if filled else ""
    print(f"episode {episode}  {session}  {rows} 帧{note}  原录制 {a:.2f}–{b:.2f} s  任务名 {parent!r}")
    for text, n, start, end in runs:
        print(f"    {text}  {n} 帧  {start:.2f}–{end:.2f} s")


arg = sys.argv[1] if len(sys.argv) > 1 else ""
root = Path(arg) if arg and Path(arg).is_dir() else ROOT / arg.rstrip("/").split("/")[-1]
if not arg or not (root / "meta/info.json").is_file():
    names = sorted(p.name for p in ROOT.iterdir() if (p / "meta/info.json").is_file()) if ROOT.is_dir() else []
    sys.exit(f"找不到数据集 {arg!r}；{ROOT} 下有：{'、'.join(names) or '（没有）'}")
info = json.loads((root / "meta/info.json").read_text())
version = info.get("codebase_version", "v3.0")
video_keys = [k for k, f in info["features"].items() if f.get("dtype") == "video"]
print(
    f"数据集 {root.name} · LeRobot {version} · {info['fps']} Hz · {info['total_episodes']} 个 episode · "
    f"{info['total_frames']} 帧 · 视频 {', '.join(k.removeprefix('observation.images.') for k in video_keys)}"
)
mismatches, checked = [], 0
if version == "v2.1":
    names = {r["task_index"]: r["task"] for r in read_jsonl(root / "meta/tasks.jsonl")}
    chunks = info["chunks_size"]
    for e in sorted(read_jsonl(root / "meta/episodes.jsonl"), key=lambda r: r["episode_index"]):
        i = e["episode_index"]
        data = root / info["data_path"].format(episode_chunk=i // chunks, episode_index=i)
        d = pq.read_table(data).to_pydict()
        filled = d["valid.frame"].count(False) if "valid.frame" in d else 0
        show(i, e.get("source_session", ""), len(d["task_index"]), runs_of(d["task_index"], d["source_time_s"], names), e.get("parent_task"), filled)
        if len(d["task_index"]) != e["length"]:
            mismatches.append(f"episode {i}: parquet {len(d['task_index'])} 行，episodes.jsonl 写的是 {e['length']}")
        for key in video_keys:
            n = frame_count(root / info["video_path"].format(episode_chunk=i // chunks, video_key=key, episode_index=i))
            checked += 1
            if n != e["length"]:
                mismatches.append(f"episode {i} {key}: 视频 {n} 帧，episode {e['length']} 帧")
else:
    table = pq.read_table(root / "meta/tasks.parquet").to_pydict()
    names = dict(zip(table["task_index"], table["task"]))
    episodes = [
        row
        for f in sorted((root / "meta/episodes").glob("chunk-*/file-*.parquet"))
        for row in pq.read_table(f).to_pylist()
    ]
    frames = {}
    for f in sorted((root / "data").glob("chunk-*/file-*.parquet")):
        d = pq.read_table(f).to_pydict()
        valid = d.get("valid.frame") or [True] * len(d["episode_index"])
        for ep, ti, t, ok in zip(d["episode_index"], d["task_index"], d["source_time_s"], valid):
            frames.setdefault(ep, ([], [], []))
            frames[ep][0].append(ti)
            frames[ep][1].append(t)
            frames[ep][2].append(ok)
    expected = {}
    for e in sorted(episodes, key=lambda r: r["episode_index"]):
        i = e["episode_index"]
        task_index, times, valid = frames.get(i, ([], [], []))
        show(i, e.get("source_session", ""), len(task_index), runs_of(task_index, times, names), e.get("parent_task"), valid.count(False))
        if len(task_index) != e["length"]:
            mismatches.append(f"episode {i}: data 里 {len(task_index)} 行，meta/episodes 写的是 {e['length']}")
        for key in video_keys:
            file = root / info["video_path"].format(
                video_key=key, chunk_index=e[f"videos/{key}/chunk_index"], file_index=e[f"videos/{key}/file_index"]
            )
            expected[file] = expected.get(file, 0) + e["length"]
    for file, n in expected.items():
        checked += 1
        if frame_count(file) != n:
            mismatches.append(f"{file.relative_to(root)}: 视频 {frame_count(file)} 帧，episode 合计 {n} 帧")
print(f"视频帧数核对（{checked} 个文件）：" + ("全部一致" if not mismatches else "不一致"))
for m in mismatches:
    print("  ", m)
