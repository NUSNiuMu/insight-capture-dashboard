"""Put board recordings on the review / export grid that matches Insight9's
rate, and redo an old stereo offline result so it lines up with the head frames.

Review, quality and export align every stream onto one grid (session.json
config "fps") and take a source sample for a grid time only within
config "sync_tolerance_ms" of it, each sample for one grid time at most.
Insight9's colour and infrared frames (and so the cube poses) come at
20 fps: on a 30 Hz grid they can fill at most 2 of every 3 grid times and
almost never two neighbouring ones, so the page's bar is red throughout. A tolerance under half the
grid spacing also leaves free-running cameras off the grid whenever their
phase drifts away from it. Since edge_agent.py's fit_grid the board picks
a grid Insight9 can fill when a recording starts; a recording keeps the
grid it was recorded with, and for older ones this rewrites that grid in
its session.json (the samples are not
touched; the first rewrite keeps the original as session.json.grid-backup,
and --undo puts it back; a recompute done here stays).

Runs inside the capture container, from the repository root on the host:

    docker compose -f deploy/aruco/compose.yml exec -T aruco-capture \
        python3 -u - [--fps 20] [--tolerance-ms 25] [--undo] [recording name ...] \
        < deploy/rdk_x5/set_grid.py 2>&1 | tee set_grid.log

A stereo recording whose offline result was computed before it was moved
onto the RGB head frames (pose_track._at_head_frames: its rows sat at the
infrared stamps, and review showed no valid pose at all although they were
valid) is recomputed first, here in this process.

Without names: every recording made on the RDK X5 board (session.json
"recorder": "edge"). For each it prints what review shows before and after:
the share of grid frames where everything is valid (the bar's green), the
longest such stretch, each hand's pose and the head video; and how much
Insight9's frames were delayed on their way to the board beyond the
quickest one (receive time minus Insight9's own stamp), because alignment
uses the receive time: a spread of more than ~10 ms costs grid frames.
"""

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

import __main__

# Fed on stdin, this module is "<stdin>": the recompute's process pool
# (spawn) would try to run that path again in every worker and lose them all.
if str(getattr(__main__, "__file__", "")).startswith("<"):
    del __main__.__file__

CODE = os.environ.get("CODE", "/app")
ROOT = Path(os.environ.get("ROOT", "/app/outputs/aruco-capture"))
BACKUP = "session.json.grid-backup"
sys.path.insert(0, CODE)

from insight_capture.aruco_capture import dataset, pose_track  # noqa: E402
from insight_capture.aruco_capture.capture import write_json  # noqa: E402


def summary(path):
    """What the review page shows for this recording, in one line."""
    try:
        report = dataset.align(path)[5]
    except Exception as exc:  # reported, not raised
        return "align() 出错：%s: %s" % (type(exc).__name__, exc)
    ratios, n, fps = report["valid_ratios"], report["expected_frames"], report["fps"]
    valid = np.ones(n, bool)
    for start, end in report["missing_intervals"].get("all_required", []):
        valid[int(round(start * fps)): int(round(end * fps))] = False
    longest = run = 0
    for v in valid:
        run = run + 1 if v else 0
        longest = max(longest, run)
    percent = lambda key: "%.1f%%" % (100 * ratios.get(key, 0))
    return "全部有效 %s（最长连续 %.1f 秒）；左手位姿 %s，右手位姿 %s，头部画面 %s" % (
        percent("all_required"), longest / fps, percent("left.position"), percent("right.position"),
        percent("video.head"))


def delays(path):
    """Receive time minus Insight9's stamp, less the smallest such delay (ms)."""
    import sqlite3

    parts = []
    with sqlite3.connect("file:%s?mode=ro" % (path / "capture.sqlite3"), uri=True) as db:
        for kind, name, label in (("image", "head", "彩色"), ("infrared", "left", "红外")):
            rows = db.execute(
                "SELECT t, stamp_ns FROM samples WHERE kind=? AND name=? AND stamp_ns > 0", (kind, name)
            ).fetchall()
            if len(rows) < 10:
                continue
            delay = np.array([t - stamp / 1e9 for t, stamp in rows])
            delay = 1000 * (delay - delay.min())
            parts.append("%s p50 %.1f / p90 %.1f / 最大 %.1f ms" % (
                label, np.percentile(delay, 50), np.percentile(delay, 90), delay.max()))
    return "；".join(parts) or "无"


def stale_stereo(path, meta):
    """Whether a stereo recording's offline result still has its rows at the
    infrared stamps (computed before results were moved onto head frames)."""
    if meta.get("tracking") != "stereo" or not (path / pose_track.OFFLINE_DB).is_file():
        return False
    try:
        offline = json.loads((path / pose_track.SETTINGS).read_text()).get("offline") or {}
    except (OSError, ValueError):
        offline = {}
    return "infrared_pairs" not in offline


def sessions(names):
    if names:
        return [ROOT / name for name in names]
    found = []
    for meta_path in ROOT.glob("*/session.json"):
        try:
            meta = json.loads(meta_path.read_text())
        except (OSError, ValueError):
            continue
        if meta.get("recorder") == "edge" and meta.get("status") == "stopped":
            found.append((meta.get("started_unix_ns") or 0, meta_path.parent))
    return [path for _, path in sorted(found)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--tolerance-ms", type=float, default=25.0)
    parser.add_argument("--undo", action="store_true", help="put back session.json.grid-backup")
    parser.add_argument("names", nargs="*")
    args = parser.parse_args(sys.argv[1:])
    if not 1 <= args.fps <= 120 or not 0 < args.tolerance_ms <= 100:
        sys.exit("fps 须在 1-120、容差须在 0-100 ms 之间（同 capture.py 的检查）")
    paths = sessions(args.names)
    if not paths:
        print("没找到板子录制（%s）" % ROOT)
        return
    for path in paths:
        meta_path = path / "session.json"
        meta = json.loads(meta_path.read_text())
        config = meta["config"]
        before = (int(config.get("fps", 20)), float(config.get("sync_tolerance_ms", 40)))
        print("=" * 100)
        print("%s（%.1f 秒，定位 %s）" % (path.name, meta.get("duration_s") or 0, meta.get("tracking")))
        print("    Insight9 帧到板子的额外延迟：%s" % delays(path))
        if args.undo:
            backup = path / BACKUP
            if not backup.is_file():
                print("    没有备份，不用恢复")
                continue
            print("    恢复前：网格 %d Hz、容差 %g ms：%s" % (before[0], before[1], summary(path)))
            backup.replace(meta_path)
            restored = json.loads(meta_path.read_text())["config"]
            print("    恢复后：网格 %d Hz、容差 %g ms：%s" % (
                int(restored.get("fps", 20)), float(restored.get("sync_tolerance_ms", 40)), summary(path)))
            continue
        print("    现在：网格 %d Hz、容差 %g ms：%s" % (before[0], before[1], summary(path)))
        if stale_stereo(path, meta):
            if not hasattr(pose_track, "_at_head_frames"):
                print("    【问题】容器里还是旧的 pose_track.py：先 docker compose ... up --build -d")
                continue
            print("    双目离线结果还是旧格式（按红外帧），重算到头部画面帧……")
            info = pose_track.recompute(path)
            print("    重算完：%d 对红外 → %d 个头部画面帧，有效 %s，用时 %s 秒" % (
                info.get("infrared_pairs", 0), info["frames"], info["valid_ratios"], info["elapsed_s"]))
            print("    重算后：网格 %d Hz、容差 %g ms：%s" % (before[0], before[1], summary(path)))
        if before == (args.fps, args.tolerance_ms):
            print("    网格已经是 %d Hz、%g ms，不用改" % before)
            continue
        backup = path / BACKUP
        if not backup.exists():
            backup.write_text(meta_path.read_text())
        # Re-read just before writing: the app may have added the reference
        # frame meanwhile (pose_track writes it after a recompute).
        meta = json.loads(meta_path.read_text())
        meta["config"]["fps"] = args.fps
        meta["config"]["sync_tolerance_ms"] = (
            int(args.tolerance_ms) if args.tolerance_ms.is_integer() else args.tolerance_ms
        )
        write_json(meta_path, meta)
        print("    改网格后：网格 %d Hz、容差 %g ms：%s" % (args.fps, args.tolerance_ms, summary(path)))
    pose_track.shutdown_pool()


if __name__ == "__main__":
    main()
