#!/usr/bin/env bash
# What limits the board while it records. Run on the capture host, from the
# repository root, with the board connected (the page may stay open):
#     bash deploy/rdk_x5/board_diag.sh [sunrise@192.168.127.10] 2>&1 | tee board_diag.log
# It asks for the board's sudo password once (py-spy has to attach to the
# agent) and takes about 2 minutes.
#   [0] py-spy for the board (aarch64), fetched by this computer if missing;
#   [1] the board: cores, memory, Python, the TF card;
#   [2] the fisheye cameras: frame rate asked (board.json), set
#       (VIDIOC_G_PARM) and offered at that size in MJPEG
#       (VIDIOC_ENUM_FRAMEINTERVALS);
#   [3] what Insight9 publishes, counted by a separate subscriber
#       (ros2 topic hz, 7 s per topic);
#   [4] the TF card on its own: sequential writes (dd, 512 MB, flushed) and
#       SQLite inserts the way the recorder makes them (110 KB rows, one
#       commit a second), in a process of their own;
#   [5] edge_agent.py while it records 20 s (diag_test): py-spy samples it
#       50 times a second and notes which thread holds the GIL, in which
#       function; meanwhile the page's status every second, before and
#       during the recording: VIO on the board and on the page, the stereo
#       pairs' VIO lookups (why boxes turn orange: "no VIO pose"), latency,
#       drops; then per source in that recording: rows, rate, largest gap,
#       and the recorder's own drops (also for the last link_test).
set -uo pipefail
BOARD="${1:-sunrise@192.168.127.10}"
PAGE="${PAGE:-http://127.0.0.1:8770}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

echo "== [0] 准备 py-spy（板子是 aarch64）"
if ssh "$BOARD" 'test -x ~/insight_edge/py-spy'; then
  echo "  板子上已有"
elif python3 - "$TMP" <<'EOF'
import io, json, os, re, sys, urllib.parse, urllib.request, zipfile

out = sys.argv[1]


def candidates():
    """(file name, URL) of py-spy's files: the latest release on PyPI, then
    the Aliyun mirror's index, newest last there."""
    try:
        meta = json.load(urllib.request.urlopen("https://pypi.org/pypi/py-spy/json", timeout=20))
        for f in meta.get("urls", []):
            yield f["filename"], f["url"]
    except Exception as exc:
        print("  PyPI 连不上（%s），改用阿里云镜像" % exc)
    index = "https://mirrors.aliyun.com/pypi/simple/py-spy/"
    try:
        html = urllib.request.urlopen(index, timeout=20).read().decode()
    except Exception as exc:
        print("  阿里云镜像也连不上：%s" % exc)
        return
    for href, name in reversed(re.findall(r'href="([^"]+)"[^>]*>([^<]+)</a>', html)):
        yield name.strip(), urllib.parse.urljoin(index, href)


for name, url in candidates():
    if not (name.endswith(".whl") and "aarch64" in name and "manylinux" in name):
        continue
    try:
        data = urllib.request.urlopen(url, timeout=120).read()
        wheel = zipfile.ZipFile(io.BytesIO(data))
    except Exception as exc:
        print("  下载 %s 失败：%s" % (name, exc))
        continue
    member = next((m for m in wheel.namelist() if re.search(r"\.data/scripts/py-spy$", m)), None)
    if member is None:
        continue
    path = os.path.join(out, "py-spy")
    with open(path, "wb") as f:
        f.write(wheel.read(member))
    os.chmod(path, 0o755)
    print("  已下载 %s" % name)
    sys.exit(0)
sys.exit(1)
EOF
then
  scp -q "$TMP/py-spy" "$BOARD:insight_edge/py-spy" && echo "  已拷到板子 ~/insight_edge/py-spy"
else
  echo "  【问题】下载不到 py-spy：第 [5] 步只录制，不采样"
fi

echo "== [1] 板子"
ssh "$BOARD" bash -s <<'EOF'
mhz=$(lscpu | sed -n 's/^CPU max MHz: *//p' | head -1)
echo "  CPU：$(nproc) 核，$(lscpu | sed -n 's/^Model name: *//p' | head -1)${mhz:+，最高 ${mhz%.*} MHz}"
free -m | awk '/^Mem:/ {print "  内存：" $2 " MB，可用 " $7 " MB"}'
echo "  Python：$(python3 --version 2>&1)"
echo "  录制目录：$(findmnt -n -T ~/aruco-capture -o SOURCE,FSTYPE,OPTIONS)"
for d in /sys/block/mmcblk*; do
  [ -e "$d/device/name" ] || continue
  echo "  存储卡 $(basename "$d")：$(cat "$d/device/name") $(cat "$d/device/type" 2>/dev/null)，$(( $(cat "$d/size") / 2097152 )) GB"
done
EOF

echo "== [2] 鱼眼帧率：要求的 / 相机现在的 / 这个尺寸能选的"
ssh "$BOARD" python3 - <<'EOF'
import fcntl, json, os, struct, sys

sys.path.insert(0, os.path.expanduser("~/insight_edge"))
import v4l2_reader as v  # noqa: E402  (its V4L2 structures)

ENUM_FRAMEINTERVALS = v._ioc(3, 75, 52)  # struct v4l2_frmivalenum is 52 bytes
config = json.load(open(os.path.expanduser("~/insight_edge/board.json"))).get("capture_config") or {}
for item in config.get("rgb", []):
    name, device = item.get("name"), item.get("device")
    try:
        fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    except (OSError, TypeError) as exc:
        print("  %s：打不开 %s（%s）" % (name, device, exc))
        continue
    try:
        parm = v._StreamParm(type=v.BUF_TYPE_VIDEO_CAPTURE)
        fcntl.ioctl(fd, v.VIDIOC_G_PARM, parm)
        capture = parm.parm.capture
        tpf = capture.timeperframe
        fmt = v._Format(type=v.BUF_TYPE_VIDEO_CAPTURE)
        fcntl.ioctl(fd, v.VIDIOC_G_FMT, fmt)
        width, height = fmt.fmt.pix.width, fmt.fmt.pix.height
        offered = []
        for index in range(32):
            buf = bytearray(struct.pack("13I", index, v.PIX_FMT_MJPEG, width, height, *([0] * 9)))
            try:
                fcntl.ioctl(fd, ENUM_FRAMEINTERVALS, buf, True)
            except OSError:
                break
            kind = struct.unpack_from("I", buf, 16)[0]
            num, den = struct.unpack_from("II", buf, 20)
            if kind == 1:  # discrete
                offered.append("%g" % (den / num) if num else "?")
                continue
            num2, den2 = struct.unpack_from("II", buf, 28)  # the longest interval: the lowest rate
            offered.append("%g～%g（连续可调）" % (den2 / num2 if num2 else 0, den / num if num else 0))
            break
        print("  %s：要求 %s fps；相机现在 %s fps（%dx%d MJPEG，%s设帧率）；这个尺寸能选 %s fps" % (
            name, item.get("fps"), "%g" % (tpf.denominator / tpf.numerator) if tpf.numerator else "?",
            width, height, "可以" if capture.capability & v.CAP_TIMEPERFRAME else "不能",
            "、".join(offered) or "?"))
    except OSError as exc:
        print("  %s：读不到 %s 的帧率（%s）" % (name, device, exc))
    finally:
        os.close(fd)
EOF

echo "== [3] Insight9 实际发的频率（另起一个订阅者数，每个话题 7 秒）"
ssh "$BOARD" bash -s <<'EOF'
if ! source /opt/tros/humble/setup.bash >/dev/null 2>&1; then
  echo "  没有 /opt/tros/humble/setup.bash，跳过"
  exit 0
fi
eval "$(python3 - <<'PY'
import json, os, shlex
config = json.load(open(os.path.expanduser("~/insight_edge/board.json"))).get("capture_config") or {}
head = config.get("head") or {}
topics = [head.get(k) for k in ("vio_topic", "imu_topic", "image_topic")] + ["/tf"]
print("export ROS_DOMAIN_ID=%d" % int(config.get("ros_domain_id") or 0))
print("TOPICS=%s" % shlex.quote(" ".join(t for t in topics if t)))
PY
)"
for topic in $TOPICS; do
  rate=$(timeout -s INT 7 ros2 topic hz "$topic" 2>/dev/null | sed -n 's/^average rate: //p' | tail -1)
  echo "  $topic：${rate:-收不到} Hz"
done
EOF

echo "== [4] 存储卡单独测（不在录制时）"
ssh "$BOARD" bash -s <<'EOF'
cd ~/aruco-capture || exit 0
echo "  dd 顺序写 512 MB：$(dd if=/dev/zero of=.bench bs=4M count=128 conv=fdatasync 2>&1 | tail -1)"
rm -f .bench
python3 - <<'PY'
import os, sqlite3, time

path = os.path.expanduser("~/aruco-capture/.bench.sqlite3")
for p in (path, path + "-journal"):
    if os.path.exists(p):
        os.remove(p)
db = sqlite3.connect(path)
db.execute("PRAGMA journal_mode=DELETE")
db.execute("PRAGMA synchronous=NORMAL")
db.execute("CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)")
db.execute("CREATE INDEX sample_time ON samples(kind,name,t)")
db.commit()
blob = os.urandom(110_000)  # one 1280x720 fisheye JPEG
start = last = time.monotonic()
rows, longest = 0, 0.0
while time.monotonic() - start < 15:
    db.execute("INSERT INTO samples VALUES(?,?,?,?,?)", ("image", "cam%d" % (rows % 4), rows / 240, rows, blob))
    rows += 1
    if time.monotonic() - last >= 1:
        t0 = time.monotonic()
        db.commit()
        longest = max(longest, time.monotonic() - t0)
        last = time.monotonic()
db.commit()
elapsed = time.monotonic() - start
db.close()
os.remove(path)
print("  SQLite 写入（同录制的方式）：%.1f MB/s，%.0f 行/秒，最长一次提交 %.2f 秒" % (
    rows * 0.11 / elapsed, rows / elapsed, longest))
PY
EOF

echo "== [5] 录 20 秒（diag_test），同时用 py-spy 看谁占着 GIL，并每秒记一次页面状态"
# The page's status once a second until told to stop: a few seconds before
# the recording, then during it.
python3 - "$PAGE" "$TMP/page.jsonl" "$TMP/stop" <<'EOF' &
import json, os, sys, time, urllib.request

page, out, stop = sys.argv[1:4]
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
keep = ("board_hz", "sent_hz", "dropped_s", "latency_ms", "msgs_s", "writes_s", "cpu_percent", "queue_mb")
end = time.monotonic() + 180
with open(out, "w") as f:
    while not os.path.exists(stop) and time.monotonic() < end:
        try:
            status = json.load(opener.open(page + "/api/status", timeout=3))
            edge = status.get("edge") or {}
            row = {
                "recording": bool(status.get("recording")),
                "queue_drops": status.get("queue_drops") or {},
                "rates": status.get("source_rates_hz") or {},
                "vio_lookup": status.get("vio_lookup") or {},
                **{k: edge.get(k) for k in keep},
            }
        except Exception as exc:
            row = {"error": str(exc)}
        f.write(json.dumps(row, ensure_ascii=False) + "\n")
        f.flush()
        time.sleep(1)
EOF
SAMPLER=$!
sleep 4
if ssh "$BOARD" 'python3 ~/insight_edge/edge_ctl.py start diag_test'; then
  if ssh "$BOARD" 'test -x ~/insight_edge/py-spy'; then
    echo "  （py-spy 要用 sudo，可能要输入板子密码）"
    ssh -t "$BOARD" 'sudo ~/insight_edge/py-spy record --pid "$(systemctl show -p MainPID --value insight-edge)" --duration 20 --rate 50 --gil --nonblocking --format raw -o /tmp/edge_gil.txt > /tmp/edge_gil.log 2>&1; grep -iE "error|wrote" /tmp/edge_gil.log | tail -2'
    scp -q "$BOARD:/tmp/edge_gil.txt" "$TMP/edge_gil.txt" || echo "  【问题】py-spy 没有产出（见上一行）"
  else
    sleep 20
  fi
  ssh "$BOARD" 'python3 ~/insight_edge/edge_ctl.py stop'
fi
sleep 1
touch "$TMP/stop"
wait "$SAMPLER"
python3 - "$TMP/page.jsonl" <<'EOF'
import json, sys

rows = [json.loads(line) for line in open(sys.argv[1]) if line.strip()]
failed = [r["error"] for r in rows if "error" in r]
if failed:
    print("  读不到页面状态 %d 次（%s）" % (len(failed), failed[-1]))
rows = [r for r in rows if "error" not in r]


def mean(values):
    values = [v for v in values if isinstance(v, (int, float))]
    return "%.1f" % (sum(values) / len(values)) if values else "-"


def vio_board(row):
    return next((v for k, v in (row.get("board_hz") or {}).items() if k.startswith("ros:") and "vio" in k), None)


for title, part in (("录制前", [r for r in rows if not r["recording"]][:4]), ("录制中", [r for r in rows if r["recording"]])):
    if not part:
        print("  %s：没有记到" % title)
        continue
    print("  %s（%d 秒）：板子收 VIO %s Hz，页面 VIO %s Hz，页面双目 %s Hz，页面头部 %s Hz；延迟 %s ms；正在丢 %s 帧/秒；板子 CPU %s%%" % (
        title, len(part), mean(vio_board(r) for r in part), mean(r["rates"].get("vio/head") for r in part),
        mean(r["rates"].get("stereo/head") for r in part), mean(r["rates"].get("image/head") for r in part),
        mean((r.get("latency_ms") or {}).get("p50") for r in part), mean(r.get("dropped_s") for r in part),
        mean(r.get("cpu_percent") for r in part)))
    lookup = part[-1].get("vio_lookup") or {}
    if lookup.get("frames"):
        print("    最近 %d 帧双目找 VIO 的结果：%s（hit、waited 是找到了；timeout、no_vio 是没找到，框变橙色）" % (
            lookup["frames"], json.dumps(lookup.get("outcomes"), ensure_ascii=False)))
        if lookup.get("failed_ahead_ms") or lookup.get("failed_gap_ms"):
            print("    没找到的帧：比最新 VIO 早到 %s ms，前后两个 VIO 相隔 %s ms；最多等 %s ms" % (
                json.dumps(lookup.get("failed_ahead_ms")), json.dumps(lookup.get("failed_gap_ms")),
                lookup.get("wait_limit_ms")))
    if title == "录制中":
        print("    板子录制队列丢掉的：%s" % (json.dumps(part[-1].get("queue_drops"), ensure_ascii=False) if part[-1].get("queue_drops") else "无"))
EOF
if [ -s "$TMP/edge_gil.txt" ]; then
  python3 - "$TMP/edge_gil.txt" <<'EOF'
import collections, os, re, sys

TICKS = 20 * 50  # --duration 20 --rate 50
threads, functions, held = collections.Counter(), collections.Counter(), 0


def frame(text):
    """'func (/path/file.py:12)' -> ('func', 'file.py', '12')."""
    m = re.match(r"(.*) \((.*?)(?::(\d+))?\)$", text)
    return (m.group(1), os.path.basename(m.group(2)), m.group(3) or "") if m else (text, "", "")


for line in open(sys.argv[1]):
    stack, _, count = line.rstrip("\n").rpartition(" ")
    if not stack or not count.isdigit():
        continue
    n = int(count)
    held += n
    frames = [frame(f) for f in stack.split(";")]
    # The thread by its own entry function, past threading.py and the pool's worker.
    own = [f for f in frames if f[1] not in ("threading.py", "thread.py")] or frames
    threads["%s (%s:%s)" % own[0]] += n
    functions["%s (%s)" % frames[-1][:2]] += n
print("  %d 次采样里有 %d 次有线程拿着 GIL（%.0f%% 的时间）" % (TICKS, held, 100.0 * held / TICKS))
print("  按线程（入口函数）占的时间：")
for key, n in threads.most_common(12):
    print("    %5.1f%%  %s" % (100.0 * n / TICKS, key))
print("  按函数（自身）占的时间：")
for key, n in functions.most_common(20):
    print("    %5.1f%%  %s" % (100.0 * n / TICKS, key))
EOF
fi
ssh "$BOARD" python3 - <<'EOF'
import json, sqlite3, statistics
from pathlib import Path

root = Path.home() / "aruco-capture"
sessions = sorted(
    (p for p in root.iterdir() if (p / "capture.sqlite3").is_file()) if root.is_dir() else [],
    key=lambda p: p.stat().st_mtime,
    reverse=True,
)


def report(path):
    """Per source: rows, rate, largest gap; lost frames for stamped sources
    (gaps of at least 1.75 times the typical spacing, as edge_check.sh: a
    fisheye taken from 60 down to 30 fps is about 33 or now and then 50 ms apart,
    and those are not losses), and session.json's queue_drops: rows the
    recorder itself had to drop."""
    series = {}
    db = sqlite3.connect("file:%s?mode=ro" % (path / "capture.sqlite3"), uri=True)
    try:
        for kind, name, t, stamp in db.execute("SELECT kind, name, t, stamp_ns FROM samples"):
            series.setdefault("%s/%s" % (kind, name), []).append((t, stamp))
    finally:
        db.close()
    try:
        meta = json.loads((path / "session.json").read_text())
    except (OSError, ValueError):
        meta = {}
    print("  %s：%.1f 秒，%s 行，%.1f MB，写入 %.1f MB/s" % (
        path.name, meta.get("duration_s") or 0, meta.get("rows"), (meta.get("bytes") or 0) / 1e6,
        (meta.get("bytes") or 0) / 1e6 / (meta.get("duration_s") or 1)))
    print("    录制队列丢掉的：%s" % (json.dumps(meta.get("queue_drops"), ensure_ascii=False) if meta.get("queue_drops") else "无"))
    for key in sorted(series):
        rows = series[key]
        stamped = all(stamp for _, stamp in rows)
        times = sorted(stamp / 1e9 for _, stamp in rows) if stamped else sorted(t for t, _ in rows)
        gaps = [b - a for a, b in zip(times, times[1:])]
        if not gaps or times[-1] <= times[0]:
            print("    %-26s %7d 行" % (key, len(rows)))
            continue
        typical = statistics.median(gaps)
        lost = "%d 个" % sum(round(g / typical) - 1 for g in gaps if g >= 1.75 * typical) if stamped and typical > 0 else "-"
        print("    %-26s %7d 行  %6.1f Hz  最大间隔 %6.0f ms  丢 %s" % (
            key, len(rows), (len(times) - 1) / (times[-1] - times[0]), max(gaps) * 1000, lost))


for prefix in ("diag_test_", "link_test_"):
    path = next((p for p in sessions if p.name.startswith(prefix)), None)
    if path is not None:
        report(path)
EOF
