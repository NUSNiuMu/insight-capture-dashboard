#!/usr/bin/env bash
# Checks the board's data end to end, with the capture page running:
#   [1] which edge_agent.py the board runs (batched sending or the old one);
#   [2] what the page sees, three times 3 s apart: per source the frames/s the
#       board gets (what it records) and sends on, and what the page gets;
#       link MB/s, messages and writes per second, frames dropped per second,
#       latency, the board's send queue;
#   [3] a 10 s test recording on the board (named link_test; it is copied to
#       this computer like any other), then per source in it: rows, rate,
#       largest gap and lost frames (gaps of 1.75 typical spacings or more);
#       the tracking it was recorded with (stereo also records the infrared
#       pair), MB/s written and rows the recorder dropped; the same for the
#       first 60 s of the newest earlier recording, made before this check.
# Run on the capture host, from the repository root:
#     bash deploy/rdk_x5/edge_check.sh [sunrise@192.168.127.10] 2>&1 | tee edge_check.log
set -uo pipefail
BOARD="${1:-sunrise@192.168.127.10}"
PAGE="${PAGE:-http://127.0.0.1:8770}"

echo "== [1] 板子上的 edge_agent.py"
if ssh -o ConnectTimeout=5 "$BOARD" 'grep -q "^BATCH_BYTES" ~/insight_edge/edge_agent.py'; then
  echo "  新版（成批发送）"
else
  echo "  【问题】还是旧版或连不上板子：先运行 bash deploy/rdk_x5/deploy_edge.sh"
fi

echo "== [2] 页面看到的数据（3 次，间隔 3 秒）"
python3 - "$PAGE" <<'EOF'
import json, sys, time, urllib.request
page = sys.argv[1]
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
edge, status = {}, {}
for i in range(3):
    if i:
        time.sleep(3)
    try:
        status = json.load(opener.open(page + "/api/status", timeout=5))
    except Exception as exc:
        print("  读不到页面状态（%s/api/status）：%s" % (page, exc))
        sys.exit(0)
    edge = status.get("edge") or {}
    if not edge.get("connected"):
        print("  第 %d 次：板子未连接（%s）" % (i + 1, edge.get("message") or ""))
        continue
    latency = (edge.get("latency_ms") or {}).get("p50")
    print("  第 %d 次：板子收 %s MB/s，发 %s MB/s；发出 %s 条/秒，写入 %s 次/秒；正在丢 %s 帧/秒；延迟 %s ms；发送队列 %s MB；CPU %s%%" % (
        i + 1, edge.get("board_mb_s"), edge.get("sent_mb_s"), edge.get("msgs_s"), edge.get("writes_s"),
        edge.get("dropped_s"), latency, edge.get("queue_mb"), edge.get("cpu_percent")))
board, sent = edge.get("board_hz") or {}, edge.get("sent_hz") or {}
if board or sent:
    print("  %-44s %10s %10s" % ("板子上的来源", "板子收 Hz", "发出 Hz"))
    for key in sorted(set(board) | set(sent)):
        print("  %-44s %10s %10s" % (key, board.get(key, "-"), sent.get(key, "-")))
rates = status.get("source_rates_hz") or {}
if rates:
    print("  %-44s %10s" % ("页面收到的来源", "Hz"))
    for key in sorted(rates):
        print("  %-44s %10s" % (key, rates[key]))
EOF

echo "== [3] 板子上录 10 秒测试（名称 link_test）"
MADE=0
if ssh "$BOARD" 'python3 ~/insight_edge/edge_ctl.py start link_test'; then
  sleep 10
  ssh "$BOARD" 'python3 ~/insight_edge/edge_ctl.py stop' && MADE=1
else
  echo "  没能开始测试录制（原因见上一行），只检查之前的录制"
fi
ssh "$BOARD" python3 - "$MADE" <<'EOF'
import json, sqlite3, statistics, sys
from pathlib import Path

made = sys.argv[1:] == ["1"]
root = Path.home() / "aruco-capture"
sessions = sorted(
    (p for p in root.iterdir() if (p / "capture.sqlite3").is_file()) if root.is_dir() else [],
    key=lambda p: p.stat().st_mtime,
    reverse=True,
)
test = next((p for p in sessions if p.name.startswith("link_test_")), None) if made else None
older = next((p for p in sessions if not p.name.startswith("link_test_")), None)


def report(title, path, first_s=None):
    """Per source: rows, rate and the largest gap between consecutive samples.
    Images and VIO carry their own capture stamps, so a frame lost shows up as
    a gap of about twice the typical spacing: with frames 33.3 ms apart, a
    66.7 ms gap is 1 lost and a 100 ms gap 2. Only gaps of at least 1.75 times
    the typical spacing count: a fisheye taken down from 60 to 30 fps keeps
    every 2nd or now and then every 3rd camera frame (about 33 or 50 ms apart), and
    those 50 ms gaps are not losses (counting the span over the median spacing
    instead reported 27-29 lost of 679 frames that were 30.0 per second).
    Encoder lines only have the time the board got them, which comes in
    bursts: rate and largest gap only."""
    series = {}
    db = sqlite3.connect("file:%s?mode=ro" % (path / "capture.sqlite3"), uri=True)
    try:
        for kind, name, t, stamp in db.execute("SELECT kind, name, t, stamp_ns FROM samples"):
            if first_s is not None and t > first_s + 5:
                break  # rows are written about in time order
            if first_s is None or t <= first_s:
                series.setdefault("%s/%s" % (kind, name), []).append((t, stamp))
    finally:
        db.close()
    try:
        meta = json.loads((path / "session.json").read_text())
    except (OSError, ValueError):
        meta = {}
    error = meta.get("error")
    span = max(t for rows in series.values() for t, _ in rows) if series else 0
    print("  %s：%s（%s%.1f 秒）%s" % (title, path.name, "前 " if first_s else "", span, "；记录的问题：" + error if error else ""))
    # The whole recording: tracking "stereo" also records the infrared pair
    # (kind "infrared"), which the card has to keep up with too.
    seconds, size = meta.get("duration_s") or 0, (meta.get("bytes") or 0) / 1e6
    print("    整条：定位 %s，%.1f MB，写入 %.1f MB/s，录制队列丢掉的：%s" % (
        {"stereo": "红外双目（录了两路红外）", "rgb": "RGB 彩色（没录红外）"}.get(meta.get("tracking"), meta.get("tracking")),
        size, size / seconds if seconds else 0,
        json.dumps(meta.get("queue_drops"), ensure_ascii=False) if meta.get("queue_drops") else "无"))
    for key in sorted(series):
        rows = series[key]
        stamped = all(stamp for _, stamp in rows)
        times = sorted(stamp / 1e9 for _, stamp in rows) if stamped else sorted(t for t, _ in rows)
        gaps = [b - a for a, b in zip(times, times[1:])]
        if not gaps or times[-1] <= times[0]:
            print("    %-26s %7d 行" % (key, len(rows)))
            continue
        typical = statistics.median(gaps)
        lost = "-"
        if stamped and typical > 0:
            lost = "%d 个" % sum(round(g / typical) - 1 for g in gaps if g >= 1.75 * typical)
        print("    %-26s %7d 行  %6.1f Hz  最大间隔 %6.0f ms  丢 %s" % (
            key, len(rows), (len(times) - 1) / (times[-1] - times[0]), max(gaps) * 1000, lost))


if test is not None:
    report("这次的测试录制", test)
if older is not None:
    report("之前最新的一条录制", older, first_s=60)
if test is None and older is None:
    print("  板子上没有录制（%s）" % root)
EOF
