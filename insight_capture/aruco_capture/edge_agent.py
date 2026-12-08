#!/usr/bin/env python3
"""RDK X5 capture agent: the board collects and records, capture hosts process.

Runs on the board (systemd unit insight-edge, see deploy/rdk_x5/). It owns the
devices: Insight9's ROS 2 topics, the USB fisheye cameras (v4l2_reader.py: the
camera's own JPEG with its kernel capture time) and the encoder serial lines.

All of that shares one Python interpreter, so one GIL, on Cortex-A55 cores:
whatever can run in a process of its own does. Each fisheye has its reader
process, which also drops the frames above the asked rate; with rgb_record
"head" (rgb_pick.py) the fisheyes run at their native 60 fps and a recording
keeps only each one's frame nearest to every head frame. Insight9's IMU and
CameraInfo topics are read by ros_side.py.

Recording happens here, on the board's own storage, in the capture host's
session format (Recorder), whether or not a capture host is connected: a board
records on its own (edge_ctl.py, or a host's page) and a capture host copies
the finished sessions over when the board is plugged in (SyncServer), then
tracks the cubes offline, reviews and exports them. While a host is connected
it also gets every sample live for its tracking view. The board keeps the
capture configuration the last host sent (BoardStore), so it can record after
a reboot without one.

Live link: TCP port 8765, one capture host at a time. Every message is
struct "!II" (JSON header length, payload length) + JSON header + payload.
  board -> host: hello, board, hb (every 100 ms, stamped when written to the
                 socket, for the host's clock offset estimate), stats, state,
                 graph, jpeg, ros, tf, serial, record_state, scan_result,
                 write_result, record_result, config_ack, insight,
                 insight_result, busy
  host -> board: config, scan, serial_write, record_start, record_stop,
                 insight_action, ping
Control messages (heartbeats, states, replies...) go ahead of the samples, and
images that would arrive late are dropped (Link), so a slow cable thins the
live view instead of delaying it and the page's requests are answered at once.
Every data message carries "t": this board's time.monotonic() when the sample
arrived here (for the cameras, the kernel capture time).
Session copies: TCP port 8766 (SyncServer), same framing.
Local control: 127.0.0.1:8767, one JSON object per line (edge_ctl.py).

Insight9 can keep its USB network and web page up while its camera pipeline
is stopped ("Device Sleep" on that page), publishing nothing. InsightGuard
notices the missing data and wakes it (or restarts its pipeline, or reboots
it) over the HTTP API its own web page uses, so nobody has to pull its power.

While the current host has been heard from within BUSY_S, another one is
turned away ("busy"), so the capture service and a probe cannot keep
disconnecting each other; a silent connection is replaced. Only hosts on the
--allow networks may connect (default: the direct cable's 192.168.127.0/24
and this board itself).

Runs from a directory that also holds devices.py, v4l2_reader.py, ros_side.py,
encoder_line.py, camera_frames.py and rgb_pick.py:
    source /opt/tros/humble/setup.bash
    python3 edge_agent.py
"""

import argparse
import copy
import fcntl
import hashlib
import importlib
import ipaddress
import json
import math
import os
import re
import select
import shutil
import signal
import socket
import socketserver
import sqlite3
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from collections import defaultdict, deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))  # the modules below sit next to this file on the board
import devices  # noqa: E402  (the page's own scan, so the output format is identical)
import encoder_line  # noqa: E402  (the encoder protocol, parsed as sources.py does)
import v4l2_reader  # noqa: E402
import camera_frames  # noqa: E402
import rgb_pick  # noqa: E402  (which fisheye frames a recording keeps, as Capture does)

VERSION = 3
BUSY_S = 5.0
HEARTBEAT_S = 0.1
MAX_AGE_S = 0.5  # an image still waiting to be sent after this long is dropped, not sent late
STALE_S = 5.0  # any other sample (VIO, IMU, encoder) still waiting this long is dropped too
BATCH_BYTES = 256 << 10  # the sender writes what is queued, up to this much, with one sendall
# How long a thread may hold the GIL while another wants it (Python's default
# is 5 ms). Every read or write lets the GIL go, and while ROS keeps a thread
# busy the reader or writer then waits up to this long to get it back.
SWITCH_INTERVAL_S = 0.001
# Messages sent ahead of the samples (in their own order), so states, replies
# and heartbeats never wait behind a backlog of images on a slow link.
CONTROL_TYPES = frozenset(
    {
        "hello", "board", "state", "stats", "record_state", "graph", "tf", "config_ack",
        "scan_result", "write_result", "record_result", "insight", "insight_result",
    }
)
READER = HERE / "v4l2_reader.py"
SIDE = HERE / "ros_side.py"
# Read by ros_side.py in a process of its own (see there): 400 Hz of IMU and
# three 20 Hz CameraInfo topics would cost this process's GIL ~40%.
SIDE_TYPES = ("sensor_msgs/msg/Imu", "sensor_msgs/msg/CameraInfo")
# Their type by role, for a topic Insight9 does not publish yet: ros_side.py
# subscribes from the start instead of being restarted as each one appears.
SIDE_ROLES = {
    "imu_topic": "sensor_msgs/msg/Imu",
    "info_topic": "sensor_msgs/msg/CameraInfo",
    "left_info_topic": "sensor_msgs/msg/CameraInfo",
    "right_info_topic": "sensor_msgs/msg/CameraInfo",
}
STORE = HERE / "board.json"
IMAGE_TYPES = ("sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/Image")
SUPPORTED_TYPES = IMAGE_TYPES + (
    "sensor_msgs/msg/CameraInfo",
    "sensor_msgs/msg/Imu",
    "geometry_msgs/msg/PoseStamped",
    "nav_msgs/msg/Odometry",
)
# capture.json head keys naming topics; each is also the samples' "role".
HEAD_ROLES = (
    "image_topic",
    "info_topic",
    "vio_topic",
    "imu_topic",
    "left_topic",
    "right_topic",
    "left_info_topic",
    "right_info_topic",
)
SESSION_FILES = ("capture.sqlite3", "segments.json", "session.json")
NAME = re.compile(r"[A-Za-z0-9_-]+")
INSIGHT_VENDOR = "3652"  # LooperRobotics: Insight9's USB vendor ID

_log_lock = threading.Lock()


def log(*args):
    line = " ".join([time.strftime("%H:%M:%S")] + [str(x) for x in args]) + "\n"
    with _log_lock:  # one write per line: threads do not interleave
        sys.stdout.write(line)
        sys.stdout.flush()


def write_json(path, value):
    """Atomic, like capture.write_json: a power cut leaves the old or the new file."""
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))
    temporary.replace(path)


def matrix_from_transform(translation, rotation):
    """4x4 (nested lists) from a translation and an xyzw quaternion."""
    x, y, z, w = rotation
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n else 0.0
    return [
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w), float(translation[0])],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w), float(translation[1])],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y), float(translation[2])],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _finite(values):
    try:
        return all(math.isfinite(float(v)) for v in values)
    except (TypeError, ValueError):
        return False


# ============================== protocol ==============================
def encode(header, payload=b""):
    head = json.dumps(header, separators=(",", ":"), ensure_ascii=False).encode()
    return struct.pack("!II", len(head), len(payload)) + head, payload


def read_exact(sock, n):
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    while got < n:
        k = sock.recv_into(view[got:], n - got)
        if k == 0:
            raise ConnectionError("连接已关闭")
        got += k
    return bytes(buf)


def read_message(sock):
    hlen, plen = struct.unpack("!II", read_exact(sock, 8))
    header = json.loads(read_exact(sock, hlen))
    return header, (read_exact(sock, plen) if plen else b"")


def allowed_peer(allowed, address):
    return allowed is None or any(ipaddress.ip_address(address) in network for network in allowed)


class Link:
    """TCP server for one capture host. Without a host, samples are dropped at
    once (nothing piles up). With one, messages go out in two lanes: control
    (heartbeats and CONTROL_TYPES: states, stats, replies, the ROS graph, TF)
    always goes before samples, so the page stays current and requests are
    answered at once; samples go first in, first out. An image still waiting
    MAX_AGE_S after it was queued is dropped instead of sent late (the live
    view shows fewer frames rather than older ones; the board records every
    frame anyway), and so is any other sample still waiting STALE_S; past
    max_bytes of backlog new images are dropped as well. All of these are
    counted in `dropped`. Heartbeats, states and replies are never dropped.

    The sender writes what is queued in batches (control first, up to
    BATCH_BYTES), one sendall per batch rather than per message. Each write
    lets the GIL go, and while ROS keeps a thread busy getting it back takes
    up to the switch interval (5 ms by default). With one write per message a
    board sent about 200 messages/s, on a cable that carries 117 MB/s, while
    it offers over 400 (about 220 frames, VIO 100, two encoders): the samples
    queued up without end, every image waited past MAX_AGE_S and the page
    showed none. A batch carries whatever arrived since the last write, so
    the number of writes per second no longer limits the number of messages."""

    def __init__(self, port, max_bytes, handler, on_connect, on_disconnect, allowed=None):
        self.port, self.max_bytes = port, max_bytes
        self.handler, self.on_connect, self.on_disconnect = handler, on_connect, on_disconnect
        self.allowed = allowed  # ip_network list, or None: anyone
        self.lock = threading.Lock()
        self.ready = threading.Condition(self.lock)  # something was queued
        self.conn, self.peer, self.generation = None, None, 0
        self.local = None  # this board's address on the host's connection
        self.heard = 0.0  # when the current host last sent anything (monotonic)
        # (generation, prefix, payload, size, key, max age or None: never dropped, queued at)
        self.control, self.data, self.qbytes = deque(), deque(), 0
        self.dropped = defaultdict(int)  # key -> samples dropped (late, or the backlog full)
        self.sent = defaultdict(lambda: [0, 0])  # key -> [messages, bytes]
        self.writes = 0  # sendall calls, against sent messages: how much batching helps
        threading.Thread(target=self._accept, daemon=True).start()
        threading.Thread(target=self._send_loop, daemon=True).start()

    def send(self, header, payload=b"", key=None, droppable=True):
        if self.conn is None:
            return
        prefix, payload = encode(header, payload)
        size = len(prefix) + len(payload)
        lane_control = header.get("type") in CONTROL_TYPES
        max_age = None if lane_control else MAX_AGE_S if droppable else STALE_S
        with self.lock:
            if self.conn is None:
                return
            if droppable and self.qbytes + size > self.max_bytes:
                self.dropped[key or header.get("type")] += 1
                return
            self.qbytes += size
            item = (self.generation, prefix, payload, size, key, max_age, time.monotonic())
            (self.control if lane_control else self.data).append(item)
            self.ready.notify()

    def heartbeat(self):
        """Queue a heartbeat. Its time is taken when it is written (_send_loop),
        so the host's offset estimate leaves out the time spent in this queue."""
        with self.lock:
            if self.conn is None:
                return
            self.control.append((self.generation, None, b"", 0, None, None, 0.0))
            self.ready.notify()

    def _clear_locked(self):
        self.control.clear()
        self.data.clear()
        self.qbytes = 0

    def _accept(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("0.0.0.0", self.port))
        server.listen(4)
        log("等待笔记本连接，端口", self.port)
        while True:
            conn, addr = server.accept()
            if not allowed_peer(self.allowed, addr[0]):
                log("拒绝 %s 的连接：不在 --allow 网段内" % addr[0])
                self._close(conn)
                continue
            with self.lock:
                busy = self.conn is not None and time.monotonic() - self.heard < BUSY_S
                peer = self.peer
            if busy:
                log("拒绝 %s 的连接：%s 正在使用" % (addr[0], peer))
                try:
                    conn.settimeout(1)
                    conn.sendall(b"".join(encode({"type": "busy", "peer": peer})))
                except OSError:
                    pass
                self._close(conn)
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # Small: what sits in the kernel past MAX_AGE_S is late on a slow cable
            # (256 KB, which Linux doubles, is 0.25 s at 2 MB/s and ~5 ms at gigabit).
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 256 << 10)
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            # A host that stops reading without closing fails a send after 5 s
            # instead of blocking the sender for minutes.
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("ll", 5, 0))
            try:
                local = conn.getsockname()[0]
            except OSError:
                local = None
            with self.lock:
                old, self.conn, self.peer, self.local = self.conn, conn, addr[0], local
                self.heard = time.monotonic()
                self.generation += 1
                self._clear_locked()
            if old is not None:
                self._close(old)
                log("旧连接已无响应，替换")
            log("笔记本已连接：", addr[0])
            threading.Thread(target=self._recv_loop, args=(conn,), daemon=True).start()
            self.send(
                {"type": "hello", "version": VERSION, "host": socket.gethostname(), "t": time.monotonic()},
                droppable=False,
            )
            self.on_connect()

    def _take_locked(self):
        """The next batch: control messages first, then samples in order, up
        to BATCH_BYTES (at least one message). Samples past their max age are
        dropped on the way. Returns (connection, [(prefix, payload, size, key)])."""
        conn, now, batch, size = self.conn, time.monotonic(), [], 0
        for lane in (self.control, self.data):
            while lane and (not batch or size < BATCH_BYTES):
                generation, prefix, payload, n, key, max_age, queued = lane.popleft()
                self.qbytes -= n
                if conn is None or generation != self.generation:
                    continue
                if max_age is not None and now - queued > max_age:
                    self.dropped[key or "sample"] += 1  # the live view wants it now or never
                    continue
                batch.append((prefix, payload, n, key))
                size += n
        return conn, batch

    def _send_loop(self):
        while True:
            with self.lock:
                while not self.control and not self.data:
                    self.ready.wait()
                conn, batch = self._take_locked()
            if not batch:
                continue
            parts = []
            for prefix, payload, _, _ in batch:
                if prefix is None:  # a heartbeat: stamped as it is written
                    prefix, payload = encode({"type": "hb", "t": time.monotonic()})
                parts.append(prefix)
                if payload:
                    parts.append(payload)
            try:
                conn.sendall(parts[0] if len(parts) == 1 else b"".join(parts))
            except OSError as exc:
                self._drop(conn, "发送失败: %s" % exc)
                continue
            self.writes += 1
            for _, _, n, key in batch:
                if key:
                    entry = self.sent[key]
                    entry[0] += 1
                    entry[1] += n

    def _recv_loop(self, conn):
        try:
            while True:
                header, payload = read_message(conn)
                with self.lock:
                    if self.conn is conn:
                        self.heard = time.monotonic()
                if header.get("type") == "ping":
                    continue
                try:
                    self.handler(header, payload)
                except Exception as exc:  # one bad command does not end the connection
                    log("处理笔记本消息出错：", header.get("type"), repr(exc))
        except (OSError, ConnectionError, ValueError) as exc:
            self._drop(conn, str(exc) or type(exc).__name__)

    def _drop(self, conn, why):
        with self.lock:
            if self.conn is not conn:
                return
            self.conn = None
            self.generation += 1
            self._clear_locked()
        self._close(conn)
        log("笔记本断开：", why)
        try:
            self.on_disconnect()
        except Exception as exc:
            log("断开处理出错：", repr(exc))

    @staticmethod
    def _close(conn):
        try:
            conn.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        conn.close()


# ============================== board state ==============================
def _board_id():
    """Stable per board: from the wired NIC's MAC address."""
    names = ["eth0", "end0"] + sorted(p.name for p in Path("/sys/class/net").glob("*"))
    for name in names:
        try:
            mac = (Path("/sys/class/net") / name / "address").read_text().strip()
        except OSError:
            continue
        if mac and mac != "00:00:00:00:00:00":
            return "x5-" + mac.replace(":", "")[-6:]
    return "x5-" + os.urandom(3).hex()


class BoardStore:
    """What the board keeps between boots (board.json next to this file): its
    id, which tells recordings from different boards apart, and the capture
    configuration the last capture host sent (topics, cube geometry, fps, and
    this board's own device bindings), so it can record on its own."""

    def __init__(self, path):
        self.path = Path(path)
        try:
            data = json.loads(self.path.read_text())
        except (OSError, ValueError):
            data = {}
        self.config = data.get("capture_config")
        self.board_id = data.get("board_id") or _board_id()
        if data.get("board_id") != self.board_id:
            self._write()

    def save(self, capture_config):
        if capture_config == self.config:
            return
        self.config = copy.deepcopy(capture_config)
        self._write()
        log("已保存笔记本下发的采集配置（%d 路 USB 相机，%d 个串口）"
            % (len(self.config.get("rgb", [])), len(self.config.get("serial", []))))

    def _write(self):
        write_json(self.path, {"board_id": self.board_id, "capture_config": self.config, "updated_unix": time.time()})


class HeadState:
    """The board's own view of Insight9, kept for recording without a capture
    host, as sources.py keeps it on a host: the RGB intrinsics (CameraInfo),
    IMU -> RGB extrinsic (TF), the gravity direction (IMU) and when head frames
    and VIO last arrived; with stereo tracking also both infrared CameraInfos,
    the IMU -> left infrared extrinsic and when the last infrared frame came."""

    def __init__(self):
        self.lock = threading.Lock()
        self.head = {}
        self.calibration, self.calibration_error = None, None
        self.imu_from_rgb = self.imu_from_left = None
        self.pose_from_imu = None
        self.rotations = {}  # IMU message frame -> 3x3 rotation into head.imu_frame
        self.gravity, self.gravity_up = None, None
        self.last_image = self.last_vio = self.last_infrared = 0.0
        # Insight9's own stamps of the latest head frames: the rate it really
        # delivers (fit_grid), from its exposure clock, not from arrival times.
        self.head_stamps = deque(maxlen=41)
        self.info_body = None
        self.stereo_infos = {}  # "left" / "right" -> CameraInfo fields, as recorded in session.json

    def configure(self, head):
        with self.lock:
            if any(head.get(k) != self.head.get(k) for k in ("imu_frame", "physical_imu_frame")):
                self.pose_from_imu = None
            if head.get("physical_imu_frame") and head.get("physical_imu_frame") == head.get("imu_frame"):
                self.pose_from_imu = camera_frames.identity()
            if head.get("imu_frame") != self.head.get("imu_frame") or head.get("rgb_frame") != self.head.get("rgb_frame"):
                self.imu_from_rgb, self.rotations, self.gravity, self.gravity_up = None, {}, None, None
            if head.get("imu_frame") != self.head.get("imu_frame") or head.get("left_frame") != self.head.get("left_frame"):
                self.imu_from_left = None
            if head.get("rectified", True) != self.head.get("rectified", True):
                self.calibration, self.calibration_error, self.info_body = None, None, None
            self.head = dict(head)

    def on_info(self, h):
        body = (h.get("width"), h.get("height"), tuple(h.get("p") or ()), tuple(h.get("k") or ()), tuple(h.get("d") or ()))
        if body == self.info_body:
            return
        self.info_body = body
        p, k, d = list(h.get("p") or ()), list(h.get("k") or ()), list(h.get("d") or ())
        rectified = self.head.get("rectified", True)
        if rectified and len(p) == 12:
            intrinsic = [[float(p[0]), float(p[1]), float(p[2])], [float(p[4]), float(p[5]), float(p[6])],
                         [float(p[8]), float(p[9]), float(p[10])]]
        elif not rectified and len(k) == 9:
            intrinsic = [[float(x) for x in k[i : i + 3]] for i in (0, 3, 6)]
        else:
            return
        if not rectified and any(abs(float(x)) > 1e-8 for x in d):
            self.calibration, self.calibration_error = None, "头部输入须为已校正图像；请使用 image_rect_raw"
            return
        if intrinsic[0][0] > 0 and intrinsic[1][1] > 0 and _finite(sum(intrinsic, [])):
            self.calibration = {
                "intrinsic": intrinsic,
                "width": h.get("width"),
                "height": h.get("height"),
                "frame_id": h.get("frame_id", ""),
            }
            self.calibration_error = None

    def on_tf(self, target, source, translation, rotation):
        head = self.head
        if target != head.get("imu_frame"):
            return
        matrix = matrix_from_transform(translation, rotation)
        if source == head.get("physical_imu_frame"):
            self.pose_from_imu = matrix
        if source == head.get("rgb_frame"):
            self.imu_from_rgb = matrix
        if source == head.get("left_frame"):
            self.imu_from_left = matrix
        self.rotations[source] = [row[:3] for row in matrix[:3]]

    def on_head_frame(self, stamp, now):
        # A frame without a stamp is timed by its arrival instead.
        self.head_stamps.append(int(stamp) if stamp else int(now * 1e9))

    def frame_rate(self):
        """Head frames per second over the latest 40, from Insight9's stamps,
        or None while too few have come or they stopped."""
        stamps = sorted(set(self.head_stamps))
        if len(stamps) < 11 or time.monotonic() - self.last_image > 2:
            return None
        gaps = sorted(b - a for a, b in zip(stamps, stamps[1:]))
        median = gaps[len(gaps) // 2]
        return 1e9 / median if median > 0 else None

    def on_stereo_info(self, side, h):
        """An infrared CameraInfo (ros_side.py: on change, else once a second),
        kept as session.json records it for the offline stereo solve."""
        if len(h.get("p") or ()) == 12 and h.get("width") and h.get("height"):
            self.stereo_infos[side] = {
                key: h.get(key) for key in ("width", "height", "distortion_model", "d", "k", "r", "p", "frame_id")
            }

    def on_imu(self, h):
        """As sources.py: at rest the accelerometer reads +1 g pointing up;
        samples dominated by motion are skipped. A mean of n_rest samples
        (ros_side.py, every 0.1 s) moves the estimate as those n_rest did one
        by one: weight 1 - 0.98^n_rest, 0.55 for 40."""
        a = list(h.get("a") or ())
        if len(a) != 3 or not _finite(a) or abs(math.sqrt(sum(x * x for x in a)) - 9.81) > 1.5:
            return
        frame = h.get("frame_id", "")
        if frame not in ("", self.head.get("imu_frame")):
            rotation = self.rotations.get(frame)
            if rotation is None:
                return  # its TF comes within a second
            a = [sum(rotation[i][j] * a[j] for j in range(3)) for i in range(3)]
        weight = 1 - 0.98 ** max(1, int(h.get("n_rest") or 1))
        g = a if self.gravity is None else [(1 - weight) * x + weight * y for x, y in zip(self.gravity, a)]
        norm = math.sqrt(sum(x * x for x in g))
        self.gravity = g
        self.gravity_up = [x / norm for x in g]


def raw_to_bgr(encoding, height, width, step, data):
    """BGR from a sensor_msgs/Image's fields, as capture.raw_bgr_gray does it."""
    import cv2

    encoding = encoding.lower()
    h, w = height, width
    if encoding in ("nv12", "nv21"):
        yuv = data[: step * h * 3 // 2].reshape(h * 3 // 2, step)[:, :w]
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_NV12 if encoding == "nv12" else cv2.COLOR_YUV2BGR_NV21)
    rows = data[: step * h].reshape(h, step)
    if encoding in ("mono8", "8uc1"):
        return cv2.cvtColor(rows[:, :w], cv2.COLOR_GRAY2BGR)
    if encoding in ("bgr8", "rgb8"):
        pixels = rows[:, : w * 3].reshape(h, w, 3)
        return pixels if encoding == "bgr8" else cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    if encoding in ("bgra8", "rgba8"):
        pixels = rows[:, : w * 4].reshape(h, w, 4)
        return cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR if encoding == "bgra8" else cv2.COLOR_RGBA2BGR)
    if encoding in ("yuv422_yuy2", "yuyv", "yuy2"):
        return cv2.cvtColor(rows[:, : w * 2].reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
    if encoding in ("yuv422", "uyvy"):
        return cv2.cvtColor(rows[:, : w * 2].reshape(h, w, 2), cv2.COLOR_YUV2BGR_UYVY)
    raise ValueError(f"不支持的头部彩色图编码：{encoding}")


def head_jpeg(header, payload, rotate=True):
    """The recorded copy of a ROS image, as Capture records it: the head frame
    rotated 90° clockwise (Insight9 is mounted sideways; detection rotates it
    back), JPEG encoded at OpenCV's default quality."""
    import cv2
    import numpy as np

    data = np.frombuffer(payload, np.uint8)
    if header.get("msg") == "CompressedImage":
        bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
    else:
        bgr = raw_to_bgr(header["encoding"], int(header["height"]), int(header["width"]), int(header["step"]), data)
    if bgr is None:
        return None
    ok, jpeg = cv2.imencode(".jpg", cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE) if rotate else bgr)
    return jpeg.tobytes() if ok else None


# Review / export grid rates a board recording may be put on (Insight9 offers
# 20, 30, 40 and 50 fps).
GRID_RATES = (60, 50, 40, 30, 25, 20, 15, 10, 5)


def fit_grid(config, insight9_fps):
    """(fps, sync_tolerance_ms) of a board recording's review / export grid.

    Alignment (dataset.align) takes a source sample for a grid time only within
    the tolerance of it, each sample for one grid time at most. A stream slower
    than the grid can therefore never fill it: Insight9's 20 fps head frames
    and poses filled at most 2 of every 3 frames of a 30 Hz grid and the
    review bar came out red, while the live view was fine. So the configured
    fps, kept unless a required stream is slower: Insight9's measured rate or
    a fisheye's configured fps, taken as the GRID_RATES value within 5 % of
    it (19.98 measured is 20), then the largest of GRID_RATES not above that.
    The tolerance is at least half that stream's frame spacing, or a
    free-running camera only lands on the grid while its phase happens to
    (10 ms on a 20 Hz grid: 0-100 % depending on the phase)."""
    fps = int(config.get("fps", 20))
    tolerance = float(config.get("sync_tolerance_ms", 40))
    rates = [float(x["fps"]) for x in config.get("rgb", []) if x.get("fps")]
    if insight9_fps:
        rates.append(float(insight9_fps))
    if rates:
        slowest = min(rates)
        nominal = next((r for r in GRID_RATES if abs(r - slowest) <= 0.05 * r), slowest)
        if fps > nominal:
            fps = next((r for r in GRID_RATES if r <= nominal), max(1, int(nominal)))
        tolerance = max(tolerance, float(math.ceil(500.0 / nominal)))
    else:
        tolerance = max(tolerance, float(math.ceil(500.0 / fps)))
    if tolerance.is_integer():
        tolerance = int(tolerance)
    return fps, tolerance


INFRARED_JPEG_QUALITY = 90


def infrared_jpeg(header, payload):
    """An infrared frame (mono8 sensor_msgs/Image) as a grayscale JPEG, not
    rotated: what pose_track.py's stereo solve detects on. At quality 90 the
    refined ArUco corners (apriltag) of 22-60 px markers in a noisy 640x480
    frame moved 0.06 px on average (p95 0.15 px) from those found on the raw
    frame, 0.04 px at quality 95, for 49 KB a frame instead of 87 KB."""
    import cv2
    import numpy as np

    if header.get("encoding", "").lower() not in ("mono8", "8uc1"):
        return None
    height, width, step = int(header["height"]), int(header["width"]), int(header["step"])
    gray = np.frombuffer(payload, np.uint8)[: step * height].reshape(height, step)[:, :width]
    ok, jpeg = cv2.imencode(".jpg", gray, [cv2.IMWRITE_JPEG_QUALITY, INFRARED_JPEG_QUALITY])
    return jpeg.tobytes() if ok else None


def opencv_missing():
    try:
        importlib.import_module("numpy")
        importlib.import_module("cv2")
    except ImportError:
        return "板子缺少 OpenCV，无法录制头部图像：sudo apt install python3-opencv"
    return None


# ============================== recorder ==============================
class Recorder:
    """Records sessions on the board in the capture host's format, so a synced
    session is reviewed, recomputed and exported there unchanged:

        <root>/<label>_<YYYYmmdd_HHMMSS>/capture.sqlite3  samples(kind, name, t, stamp_ns, payload)
                                         session.json     config, calibration, imu_from_rgb, ...
                                         segments.json    []

    Rows as Capture writes them: each head frame as a JPEG rotated 90°
    clockwise (encoded here, on a small thread pool), each fisheye frame as
    the camera's own JPEG, valid VIO samples and encoder widths as JSON. t is
    seconds since the session started, on this board's monotonic clock: when
    a sample got here (a fisheye frame: its kernel capture time). No poses:
    the capture host tracks the cubes offline after copying (pose_track.py),
    and sets the reference frame from the gravity direction stored here.
    With stereo tracking the infrared pair is recorded too (kind "infrared",
    names "left" / "right": grayscale JPEG, not rotated, Insight9's shared
    stamp; not "image", so review and export never take them for a camera
    view), with both CameraInfos and the IMU -> left infrared extrinsic in
    session.json: the offline solve then tracks on the pair, as the capture
    host's live view does, instead of on the RGB frame (2-4 MB/s more on the
    card).

    SQLite runs with a rollback journal, not WAL: a TF card should write every
    byte once (WAL writes it again at checkpoints). Rows are committed every
    second, so a power cut loses at most that; the session is closed properly
    at the next start (recover()).

    Rows wait in memory, up to QUEUE_BYTES, and the writer inserts up to
    BATCH_ROWS of them with one statement. A TF card can hold a commit for
    seconds (measured on a board's card: 33 MB/s sequential, SQLite inserts
    25 MB/s with one commit taking 4.2 s); 256 MB rides out 17 s of that at
    the ~15 MB/s four 30 fps fisheyes and the head make. One statement for
    many rows also gives the GIL away once per batch instead of once a row:
    the old 2000-row queue (~5 s) overflowed while the writer, waiting for
    the GIL after every row, wrote 11.5 MB/s, and 39% of a 20 s test
    recording was dropped."""

    HEAD_BACKLOG = 12  # ROS frames waiting to be encoded before new ones are dropped (head + infrared pair)
    QUEUE_BYTES = 256 << 20
    BATCH_ROWS = 64  # 320 parameters a statement: under the 999 of old SQLite builds
    ROW_OVERHEAD = 200  # bytes counted per row besides its payload

    def __init__(self, edge, root, min_free_start, min_free_stop):
        self.edge = edge
        self.root = Path(root).expanduser()
        self.root.mkdir(parents=True, exist_ok=True)
        self.min_free_start, self.min_free_stop = min_free_start, min_free_stop
        self.lock = threading.Lock()
        self.active = None
        self.sequence = 0
        self.pending = deque()  # ("row", session id, kind, name, t, stamp, payload) and ("close", session, done)
        self.pending_bytes = 0
        self.pending_cond = threading.Condition()
        self.statements = {}  # rows -> the INSERT for that many
        self.open = {}  # session id -> session being written
        self.encoder = ThreadPoolExecutor(max_workers=2, thread_name_prefix="head-jpeg")
        self.inflight = 0
        self.inflight_cond = threading.Condition()
        self.last_rate = (time.monotonic(), 0)
        self.write_rate = 0.0  # bytes/s while recording, for the time left
        self.unsynced = 0
        self.recover()
        self.recount()
        threading.Thread(target=self._writer, name="recorder", daemon=True).start()

    # ---- state
    def free_bytes(self):
        try:
            return shutil.disk_usage(self.root).free
        except OSError:
            return None

    def recount(self):
        self.unsynced = sum(1 for s in self.sessions() if s["status"] == "stopped" and not s["synced"])

    def state(self):
        session = self.active
        free = self.free_bytes()
        state = {
            "recording": None,
            "free_bytes": free,
            "unsynced": self.unsynced,
            "write_rate": round(self.write_rate),
        }
        if session is not None:
            state.update(
                recording=session["name"],
                started_by=session["started_by"],
                elapsed_s=round(time.monotonic() - session["started_t"], 1),
                rows=session["rows"],
                bytes=session["bytes"],
                drops=dict(session["drops"]),
                error=session["error"],
                queue_mb=round(self.pending_bytes / 1e6, 1),  # rows still waiting for the card
            )
        return state

    def writing(self):
        """Names of the sessions whose database the writer still has open: the
        one recording, and one that was stopped but whose buffered rows are
        still going to the card. Their files are not complete yet."""
        return {session["name"] for session in list(self.open.values())}

    def sessions(self):
        rows = []
        active = self.active and self.active["name"]
        writing = self.writing()
        for meta_path in sorted(self.root.glob("*/session.json")):
            directory = meta_path.parent
            try:
                meta = json.loads(meta_path.read_text())
            except (OSError, ValueError):
                continue
            files = [
                {"name": f, "size": (directory / f).stat().st_size}
                for f in SESSION_FILES
                if (directory / f).is_file()
            ]
            rows.append(
                {
                    "name": directory.name,
                    "status": (
                        "recording" if directory.name == active
                        else "stopping" if directory.name in writing
                        else meta.get("status")
                    ),
                    "started_unix_ns": meta.get("started_unix_ns"),
                    "duration_s": meta.get("duration_s"),
                    "board": (meta.get("board") or {}).get("id"),
                    "synced": (directory / ".synced").is_file(),
                    "files": files,
                    "bytes": sum(f["size"] for f in files),
                }
            )
        return rows

    # ---- control
    def start(self, label, started_by):
        problem = self.edge.recording_problem()
        if problem:
            raise ValueError(problem)
        with self.lock:
            if self.active is not None:
                raise ValueError("板子已经在录制：" + self.active["name"])
            free = self.free_bytes()
            if free is not None and free < self.min_free_start:
                raise ValueError("板子存储空间不足（剩余 %.1f GB），请先把录制同步到笔记本后清理" % (free / 1e9))
            label = (label or "").strip() or "My_Capture"
            if not NAME.fullmatch(label):
                raise ValueError("录制名称只能包含字母、数字、下划线和短横线")
            stamp = time.strftime("%Y%m%d_%H%M%S", time.gmtime(time.time() + 8 * 3600))  # Beijing time, like the workbench
            name, suffix = f"{label}_{stamp}", 2
            while (self.root / name).exists():
                name, suffix = f"{label}_{stamp}_{suffix}", suffix + 1
            directory = self.root / name
            directory.mkdir()
            db = None
            try:
                db = sqlite3.connect(directory / "capture.sqlite3", check_same_thread=False)
                db.execute("PRAGMA journal_mode=DELETE")
                db.execute("PRAGMA synchronous=NORMAL")
                db.execute("CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)")
                db.execute("CREATE INDEX sample_time ON samples(kind,name,t)")
                db.commit()
                meta = self.edge.session_meta(started_by)
                write_json(directory / "session.json", meta)
                write_json(directory / "segments.json", [])
            except Exception:
                if db is not None:
                    db.close()
                shutil.rmtree(directory, ignore_errors=True)
                raise
            self.sequence += 1
            session = {
                "id": self.sequence,
                "name": name,
                "dir": directory,
                "db": db,
                "started_t": time.monotonic(),
                "stop_t": math.inf,
                "started_by": started_by,
                "rows": 0,
                "bytes": 0,
                "drops": defaultdict(int),
                "error": None,
                "last_vio": None,
                # rgb_record "head": only each fisheye's frame nearest to every
                # head frame is written (the cameras run at 60 fps).
                "rgb_pick": (
                    rgb_pick.SharedNearestToHead(keep_s=2.0)
                    if rgb_pick.mode(self.edge.store.config) == "head" else None
                ),
            }
            self.open[session["id"]] = session
            self.active = session
        log("开始录制 %s（%s）" % (name, "笔记本" if started_by == "host" else "板子"))
        self.edge.record_changed()
        return name

    def stop(self, error=None):
        with self.lock:
            session = self.active
            if session is None:
                return None
            if session["stop_t"] != math.inf:
                raise ValueError("正在停止录制")
            session["stop_t"] = time.monotonic()
        if error and not session["error"]:
            session["error"] = error
        # Head frames still being encoded belong to the session.
        with self.inflight_cond:
            self.inflight_cond.wait_for(lambda: self.inflight == 0, timeout=3)
        if session["rgb_pick"] is not None:
            # Head frames at the very end, still waiting on a later fisheye frame.
            for name, t, (stamp, jpeg) in session["rgb_pick"].flush():
                self.add("image", name, t, stamp, jpeg)
        with self.lock:
            self.active = None
        done = threading.Event()
        with self.pending_cond:
            buffered = self.pending_bytes
            self.pending.append(("close", session, done))
            self.pending_cond.notify()
        # "stopped" (and so copyable) only once every buffered row is on the card
        # and the database is closed: a copy taken while the writer is still at
        # it is a torn file ("database disk image is malformed" on the host).
        flushing = time.monotonic()
        while not done.wait(10):
            log("停止录制 %s：还在把缓冲的数据写到卡上（还剩 %.0f MB，已等 %.0f 秒）" % (
                session["name"], self.pending_bytes / 1e6, time.monotonic() - flushing))
        flushed = time.monotonic() - flushing
        meta_path = session["dir"] / "session.json"
        meta = json.loads(meta_path.read_text())
        meta.update(
            duration_s=session["stop_t"] - session["started_t"],
            status="stopped",
            error=session["error"],
            queue_drops=dict(session["drops"]),
            rows=session["rows"],
            bytes=session["bytes"],
            stop_flush={"buffered_mb": round(buffered / 1e6, 1), "seconds": round(flushed, 1)},
        )
        write_json(meta_path, meta)
        self.recount()
        log("录制已保存 %s：%.1f 秒，%d 条，%.1f MB；停止时缓冲 %.0f MB，写完用了 %.1f 秒%s" % (
            session["name"], meta["duration_s"], session["rows"], session["bytes"] / 1e6,
            buffered / 1e6, flushed, "，" + session["error"] if session["error"] else ""))
        self.edge.record_changed()
        self.edge.reconfigure()  # device changes held back during the recording
        return session["name"]

    def note(self, error):
        """A problem worth keeping in the session's error field (first one wins)."""
        session = self.active
        if session is not None and not session["error"]:
            session["error"] = error
            log("录制问题：", error)

    # ---- samples (from any source thread)
    def add(self, kind, name, t, stamp, payload):
        session = self.active
        if session is None or not session["started_t"] <= t <= session["stop_t"]:
            return
        size = len(payload) + self.ROW_OVERHEAD
        with self.pending_cond:
            if self.pending_bytes + size > self.QUEUE_BYTES:
                session["drops"][kind + "/" + name] += 1
                return
            self.pending.append(("row", session["id"], kind, name, t - session["started_t"], int(stamp), payload))
            self.pending_bytes += size
            self.pending_cond.notify()

    def add_camera(self, name, t, stamp, jpeg):
        """A fisheye frame (kernel capture time t): written as it is, or with
        rgb_record "head" only if it is the one nearest to a head frame."""
        session = self.active
        if session is None or not session["started_t"] <= t <= session["stop_t"]:
            return
        pick = session["rgb_pick"]
        if pick is None:
            self.add("image", name, t, stamp, jpeg)
            return
        for camera, frame_t, (frame_stamp, frame) in pick.frame(name, t, (stamp, jpeg)):
            self.add("image", camera, frame_t, frame_stamp, frame)

    def add_image(self, name, header, payload, t, stamp, kind="image"):
        """A ROS image: the head frame (rotated, see head_jpeg), an rgb item
        bound to a ROS topic (a CompressedImage as it is, a raw Image encoded
        unrotated, as Capture records them) or, kind "infrared", one of the
        infrared pair (infrared_jpeg). Encoding runs on the pool."""
        session = self.active
        if session is None or not session["started_t"] <= t <= session["stop_t"]:
            return
        if kind == "image" and name == "head" and session["rgb_pick"] is not None:
            # The head frame's arrival time, as recorded: the fisheyes' frames
            # nearest to it are written (now or once a later one comes).
            for camera, frame_t, (frame_stamp, frame) in session["rgb_pick"].head(t):
                self.add("image", camera, frame_t, frame_stamp, frame)
        if kind == "image" and name != "head" and header.get("msg") == "CompressedImage":
            self.add("image", name, t, stamp, payload)
            return
        with self.inflight_cond:
            if self.inflight >= self.HEAD_BACKLOG:
                session["drops"]["%s/%s(encode)" % (kind, name)] += 1
                return
            self.inflight += 1
        self.encoder.submit(self._encode, session, kind, name, header, payload, t, stamp)

    def _encode(self, session, kind, name, header, payload, t, stamp):
        try:
            if kind == "infrared":
                jpeg = infrared_jpeg(header, payload)
            else:
                jpeg = head_jpeg(header, payload, rotate=name == "head")
            if jpeg is None:
                session["drops"]["%s/%s(encode)" % (kind, name)] += 1
            else:
                self.add(kind, name, t, stamp, jpeg)
        except Exception as exc:
            session["drops"]["%s/%s(encode)" % (kind, name)] += 1
            if not session["error"]:
                session["error"] = "图像编码失败（%s/%s）：%s" % (kind, name, exc)
        finally:
            with self.inflight_cond:
                self.inflight -= 1
                self.inflight_cond.notify_all()

    def vio(self, t):
        """VIO missing for more than 2 s inside a recording: Insight9 may have
        reset it, and poses after the gap may not line up with the ones before."""
        session = self.active
        if session is None or t < session["started_t"]:
            return
        last = session["last_vio"]
        if last is not None and t - last > 2:
            self.note("Insight9 VIO 中断 %.1f 秒（录制第 %.0f 秒），之后的位姿可能不连续" % (t - last, last - session["started_t"]))
        session["last_vio"] = t

    def _writer(self):
        last_commit = [time.monotonic()]
        while True:
            try:
                self._write_batch(last_commit)
            except Exception as exc:  # keep writing: a dead writer would never close a session
                log("录制写入出错：%r" % exc)
                time.sleep(0.5)

    def _write_batch(self, last_commit):
        with self.pending_cond:
            if not self.pending:
                self.pending_cond.wait(0.5)
            batch = []
            while self.pending and len(batch) < self.BATCH_ROWS:
                item = self.pending.popleft()
                batch.append(item)
                if item[0] != "row":
                    break  # a close ends the batch: its rows are all before it
                self.pending_bytes -= len(item[6]) + self.ROW_OVERHEAD
        rows, sid = [], None
        for item in batch:
            if item[0] == "row":
                if rows and item[1] != sid:
                    self._insert(sid, rows)
                    rows = []
                sid = item[1]
                rows.append(item[2:])
                continue
            self._insert(sid, rows)
            rows = []
            session, done = item[1], item[2]
            try:
                session["db"].commit()
                session["db"].close()
            except sqlite3.Error as exc:
                session["error"] = session["error"] or "保存失败：%s" % exc
            finally:
                self.open.pop(session["id"], None)
                done.set()
        self._insert(sid, rows)
        now = time.monotonic()
        if now - last_commit[0] >= 1:
            last_commit[0] = now
            for session in list(self.open.values()):
                try:
                    session["db"].commit()
                except sqlite3.Error as exc:
                    session["error"] = session["error"] or "写入失败：%s" % exc

    def _insert(self, sid, rows):
        """rows [(kind, name, t, stamp, payload)] into session sid, with one
        statement (one sqlite3_step: the GIL goes once for all of them)."""
        session = self.open.get(sid)
        if not rows or session is None:
            return
        sql = self.statements.get(len(rows))
        if sql is None:
            sql = self.statements[len(rows)] = "INSERT INTO samples VALUES " + ",".join(["(?,?,?,?,?)"] * len(rows))
        try:
            session["db"].execute(sql, [value for row in rows for value in row])
        except sqlite3.Error as exc:
            for kind, name, *_ in rows:
                session["drops"][kind + "/" + name] += 1
            if not session["error"]:
                session["error"] = "写入失败：%s" % exc
            return
        session["rows"] += len(rows)
        session["bytes"] += sum(len(row[4]) for row in rows)

    # ---- housekeeping
    def tick(self):
        """Every second: write rate, and stop before the card fills up."""
        session = self.active
        now = time.monotonic()
        if session is not None:
            then, written = self.last_rate
            if now > then:
                self.write_rate = 0.8 * self.write_rate + 0.2 * max(0.0, (session["bytes"] - written) / (now - then))
            self.last_rate = (now, session["bytes"])
            free = self.free_bytes()
            if free is not None and free < self.min_free_stop and session["stop_t"] == math.inf and not session.get("auto_stop"):
                session["auto_stop"] = True
                threading.Thread(target=self._auto_stop, daemon=True).start()
        else:
            self.last_rate = (now, 0)

    def _auto_stop(self):
        try:
            self.stop(error="板子存储空间不足，已自动停止录制")
        except ValueError:
            pass  # already stopping

    def recover(self):
        """Sessions a power cut or crash left as "recording": the database is
        rolled back to its last commit when opened, and the session is closed
        with the time of its last row."""
        for meta_path in self.root.glob("*/session.json"):
            try:
                meta = json.loads(meta_path.read_text())
            except (OSError, ValueError):
                continue
            if meta.get("status") != "recording":
                continue
            duration, error = 0.0, "录制异常中断（断电或程序退出），已自动结束"
            try:
                with sqlite3.connect(meta_path.parent / "capture.sqlite3") as db:
                    (duration,) = db.execute("SELECT COALESCE(MAX(t), 0) FROM samples").fetchone()
            except sqlite3.Error as exc:
                error += "；数据库：%s" % exc
            meta.update(status="stopped", duration_s=float(duration), error=error, recovered=True)
            write_json(meta_path, meta)
            log("已结束异常中断的录制 %s（%.1f 秒）" % (meta_path.parent.name, duration))

    def path(self, name, file=None):
        if not NAME.fullmatch(name or "") or (file is not None and file not in SESSION_FILES):
            raise ValueError("无效的录制或文件名")
        directory = self.root / name
        if not (directory / "session.json").is_file():
            raise ValueError("没有这条录制：" + name)
        if self.active is not None and self.active["name"] == name:
            raise ValueError("这条录制还在进行中")
        if name in self.writing():
            raise ValueError("这条录制刚停止，数据还在写到卡上，稍后再拷")
        return directory if file is None else directory / file

    def settle(self, database):
        """A capture.sqlite3 whose last write was cut off (its -journal is still
        there) is rolled back to its last commit before being copied: the copy
        takes the file alone, and without the journal it would be torn."""
        journal = database.with_name(database.name + "-journal")
        if journal.is_file() and journal.stat().st_size > 0:
            try:
                with closing(sqlite3.connect(database)) as db:
                    db.execute("SELECT count(*) FROM sqlite_master").fetchall()
                log("录制 %s 的数据库有没写完的事务，已回滚到最后一次提交" % database.parent.name)
            except sqlite3.Error as exc:
                log("录制 %s 的数据库回滚失败：%s" % (database.parent.name, exc))

    def mark_synced(self, name, by):
        write_json(self.path(name) / ".synced", {"by": by, "unix": time.time()})
        self.recount()
        self.edge.record_changed()

    def prune(self):
        """Delete the sessions already copied to a capture host."""
        removed = []
        for session in self.sessions():
            if session["synced"] and session["status"] == "stopped":
                shutil.rmtree(self.root / session["name"], ignore_errors=True)
                removed.append(session["name"])
        self.recount()
        self.edge.record_changed()
        return removed


# ============================== devices ==============================
def auto_devices(defaults):
    """For edge_probe.py on a board without a stored configuration: every USB
    camera and USB serial port on the board, named after its USB port."""
    found = devices.scan_devices()
    rgb, serial = [], []
    for x in found["video"]:
        if "-usb-" in x["device"] and x["device"].endswith("video-index0"):
            port = re.search(r"usb-[\d:.]+", x["device"]).group(0)
            rgb.append(dict(defaults, name="uvc_" + re.sub(r"\W", "_", port[4:]), device=x["device"]))
    for x in found["serial"]:
        if "/by-path/" in x["device"]:
            serial.append({"device": x["device"], "baudrate": 115200})
    return rgb, serial


class UvcWorker:
    """One USB camera through v4l2_reader.py, restarted a second after any
    failure. Frames go to the recorder and the capture host as the camera made
    them, stamped with their kernel capture time; the reader sets the camera's
    frame rate."""

    LINK_FPS = 30

    def __init__(self, edge, item):
        self.edge, self.item = edge, dict(item)
        self.name, self.key = item["name"], "image/" + item["name"]
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        self.thread.join(5)

    def _run(self):
        item, edge, key, device = self.item, self.edge, self.key, self.item["device"]
        header = v4l2_reader.HEADER
        # The cameras run at 60 fps for rgb_record "head"; the capture host's
        # live view still gets them at about LINK_FPS (the link carried ~220
        # frames a second before, more would back it up).
        gate = v4l2_reader.frame_gate(self.LINK_FPS, float(item.get("fps") or 0)) / 1e9
        sent = None
        while not self.stop.is_set():
            process = None
            # stderr goes to a file read only when the reader exits: a pipe
            # nobody drains could fill up and stall it.
            errors = tempfile.TemporaryFile()
            try:
                edge.state(key, "connecting", "等待相机，自动重连中", device)
                if not os.path.exists(device):
                    raise OSError("相机未连接")
                process = subprocess.Popen(
                    [sys.executable, str(READER), device, *v4l2_reader.command_args(item)],
                    stdout=subprocess.PIPE,
                    stderr=errors,
                )
                fd, data = process.stdout.fileno(), bytearray()
                try:  # 1 MB: a whole frame per read (the default 64 KB pipe takes 3 for a 150 KB one)
                    fcntl.fcntl(fd, getattr(fcntl, "F_SETPIPE_SZ", 1031), 1 << 20)
                except OSError:
                    pass
                last_frame, ready = time.monotonic(), False
                while not self.stop.is_set():
                    if time.monotonic() - last_frame > 4:
                        raise OSError("相机 4 秒无图像，请检查设备占用或采集格式")
                    if not select.select([fd], [], [], 0.2)[0]:
                        continue
                    chunk = os.read(fd, 1 << 20)
                    if not chunk:
                        try:
                            process.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            pass
                        errors.seek(0)
                        reason = errors.read().decode(errors="replace").strip()
                        raise OSError(
                            reason.splitlines()[-1] if reason else "相机断开或无法读取，请检查权限、占用和采集格式"
                        )
                    data.extend(chunk)
                    if len(data) > 32 << 20:
                        raise ValueError("相机图像超过缓冲上限")
                    while len(data) >= header.size:
                        stamp_ns, size = header.unpack_from(data)
                        if len(data) < header.size + size:
                            break
                        jpeg = bytes(data[header.size : header.size + size])
                        del data[: header.size + size]
                        last_frame = time.monotonic()
                        if not ready:
                            edge.state(key, "ready", "", device)
                            ready = True
                        edge.count(key, len(jpeg))
                        t = stamp_ns / 1e9
                        edge.recorder.add_camera(self.name, t, stamp_ns, jpeg)
                        if gate and sent is not None and t - sent < gate:
                            continue  # the live view keeps the rate it had (LINK_FPS)
                        sent = t
                        edge.link.send(
                            {"type": "jpeg", "name": self.name, "t": t, "stamp_ns": stamp_ns}, jpeg, key=key
                        )
            except (OSError, ValueError) as exc:
                if not self.stop.is_set():
                    edge.state(key, "disconnected", str(exc), device)
            finally:
                if process is not None:
                    process.terminate()
                    try:
                        process.wait(timeout=1)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=1)
                    process.stdout.close()
                errors.close()
            self.stop.wait(1)


class SerialWorker:
    """One encoder serial port: widths go to the recorder (parsed with
    encoder_line, as sources.py parses them), every line as it is to the
    capture host, and the host's calibration commands back to the port."""

    def __init__(self, edge, index, item):
        self.edge, self.index, self.item = edge, index, dict(item)
        self.key = "serial/%d" % index
        self.port, self.write_lock = None, threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        self.thread.join(3)

    def write(self, line):
        with self.write_lock:
            if self.port is None:
                raise ValueError("串口未连接，无法发送命令")
            self.port.write((line + "\n").encode())

    def _line(self, line, t):
        """Widths to the recorder, the port's state as sources.py reports it
        (so the board's own status is right without a host), and the line as
        it is to the capture host."""
        edge, device = self.edge, self.item["device"]
        edge.count(self.key, len(line))
        try:
            kind, value = encoder_line.parse(self.item, line)
        except encoder_line.ERRORS as exc:
            kind, value = None, None
            edge.state(self.key, "invalid", "串口格式错误: " + str(exc), device)
        if kind == "widths":
            for arm, sample in value:
                edge.recorder.add("gripper", arm, t, 0, json.dumps(sample, allow_nan=False).encode())
            valid = all(sample["valid"] for _, sample in value)
            edge.state(self.key, "ready" if valid else "invalid", "" if valid else "开合度超出标定范围", device)
        elif kind == "error":
            edge.state(self.key, "invalid", "编码器上报: " + str(value["error"]), device)
        elif kind == "angle":
            edge.state(self.key, "invalid", "标定模式：等待记录标定点", device)
        edge.link.send({"type": "serial", "index": self.index, "t": t}, bytes(line), key=self.key, droppable=False)

    def _run(self):
        edge, device = self.edge, self.item["device"]
        try:
            import serial
        except ImportError:
            edge.state(self.key, "disconnected", "板子缺少 pyserial：sudo apt install python3-serial", device)
            return
        while not self.stop.is_set():
            try:
                edge.state(self.key, "connecting", "等待编码器，自动重连中", device)
                with serial.Serial(
                    device, int(self.item.get("baudrate", 115200)), timeout=0.2, exclusive=True
                ) as port:
                    with self.write_lock:
                        self.port = port
                    # Read the port's fd directly: pyserial's read() and
                    # in_waiting are Python loops of their own, and the two
                    # encoder threads took 14% of the GIL that way.
                    fd = port.fileno()
                    data, last = bytearray(), time.monotonic()
                    while not self.stop.is_set():
                        if not select.select([fd], [], [], 0.2)[0]:
                            if time.monotonic() - last > 4:
                                raise OSError("串口 4 秒无数据，正在重新连接")
                            continue
                        try:
                            raw = os.read(fd, 4096)
                        except BlockingIOError:
                            continue
                        if not raw:
                            raise OSError("串口断开（读到空）")
                        last = time.monotonic()
                        data.extend(raw)
                        while b"\n" in data:
                            line, _, rest = data.partition(b"\n")
                            data = bytearray(rest)
                            line = line.strip()
                            if line:
                                self._line(line, last)
                        if len(data) > 4096:
                            data.clear()
                            edge.state(self.key, "invalid", "串口单行超过 4096 字节", device)
            except (OSError, ValueError, serial.SerialException) as exc:
                if not self.stop.is_set():
                    edge.state(self.key, "disconnected", str(exc), device)
            finally:
                with self.write_lock:
                    self.port = None
            self.stop.wait(1)


# ============================== Insight9 (ROS 2) ==============================
def _msg_class(type_name):
    package, _, name = type_name.split("/")
    return getattr(importlib.import_module(package + ".msg"), name)


def _xyz(v):
    return [v.x, v.y, v.z]


def _xyzw(q):
    return [q.x, q.y, q.z, q.w]


def interface_addresses():
    """{(interface, IPv4)} of every interface that has an address. DDS can only
    use an interface that already has its address when the participant is
    created; Insight9's USB NIC appears seconds before it gets 169.254.10.2."""
    result = set()
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for _, name in socket.if_nameindex():
            try:
                packed = fcntl.ioctl(probe.fileno(), 0x8915, struct.pack("256s", name[:15].encode()))  # SIOCGIFADDR
            except OSError:
                continue
            result.add((name, socket.inet_ntoa(packed[20:24])))
    finally:
        probe.close()
    return result


def link_info(address, sys_net=Path("/sys/class/net")):
    """The interface this board reaches the capture host through (the one
    holding `address`): {"interface", "speed_mbps", "duplex"}, or None. A
    cable link should say 1000 and full; 100 or half explains a slow page and
    slow copies."""
    try:
        name = next((n for n, a in interface_addresses() if a == address), None)
    except OSError:
        name = None
    if name is None:
        return None
    info = {"interface": name, "speed_mbps": None, "duplex": None}
    try:
        speed = int((sys_net / name / "speed").read_text().strip())
        info["speed_mbps"] = speed if speed > 0 else None
    except (OSError, ValueError):
        pass
    try:
        info["duplex"] = (sys_net / name / "duplex").read_text().strip() or None
    except OSError:
        pass
    return info


def insight_link(sys_net=Path("/sys/class/net")):
    """Insight9's USB network adapter, found the way EgoHalo found it:
    {"interface", "subnet", "address"}, or None when it is not plugged in.
    The adapter's MAC carries the link's subnet in its fifth byte
    (02:00:00:00:0a:01: camera 169.254.10.1, this board 169.254.10.2);
    "address" is this board's IPv4 on it (None until NetworkManager set it)."""
    try:
        addresses = dict(interface_addresses())
    except OSError:
        addresses = {}
    try:
        nets = sorted(sys_net.iterdir())
    except OSError:
        return None
    for net in nets:
        node = net / "device"
        if not node.exists():
            continue
        node = node.resolve()
        while node != node.parent:  # up to the USB device that owns the interface
            vendor = node / "idVendor"
            if vendor.exists():
                try:
                    if vendor.read_text().strip().lower() != INSIGHT_VENDOR:
                        break
                    mac = (net / "address").read_text().strip().split(":")
                    subnet = int(mac[-2], 16) if len(mac) == 6 else None
                except (OSError, ValueError):
                    break
                return {
                    "interface": net.name,
                    "subnet": subnet if subnet and 1 <= subnet <= 254 else None,
                    "address": addresses.get(net.name),
                }
            node = node.parent
    return None


_NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def insight_api(camera, path, post=False, timeout=5.0):
    """Insight9's own HTTP API, the one its web page (http://<camera>/) calls,
    no login: replies {"success", "message", "data"}. GET reads; POST {} acts
    (/api/insight-start, /api/insight-stop, /api/reboot)."""
    request = urllib.request.Request(
        "http://%s%s" % (camera, path),
        data=b"{}" if post else None,
        headers={"Content-Type": "application/json"},
        method="POST" if post else "GET",
    )
    with _NO_PROXY.open(request, timeout=timeout) as reply:
        body = json.loads(reply.read().decode("utf-8", "replace") or "{}")
    if not isinstance(body, dict):
        raise ValueError("%s 返回的不是 JSON 对象" % path)
    return body


class SideTopics:
    """ros_side.py, running for one ROS session: the IMU and CameraInfo topics
    of the plan (SIDE_TYPES), read in a process of its own, its lines handed
    to RosWorker.on_side() as they come. Restarted 2 s after it exits, and
    whenever the topics change; stopped with the session."""

    def __init__(self, worker, domain):
        self.worker, self.domain = worker, domain
        self.lock = threading.Lock()
        self.topics = {}  # topic -> type name
        self.process = None
        self.stopped = False

    def update(self, topics):
        with self.lock:
            if topics == self.topics or self.stopped:
                return
            self.topics = dict(topics)
            self._start_locked()

    def stop(self):
        with self.lock:
            self.stopped = True
            self._kill_locked()

    def _start_locked(self):
        self._kill_locked()
        if not self.topics:
            return
        command = [sys.executable, str(SIDE), "--domain", str(self.domain)]
        for topic, type_name in sorted(self.topics.items()):
            command += ["--topic", "%s=%s" % (topic, type_name)]
        errors = tempfile.TemporaryFile()  # read only when it ends: an undrained pipe could stall it
        try:
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=errors)
        except OSError as exc:
            errors.close()
            log("启动 ros_side.py 失败：", exc)
            return
        self.process = process
        log("IMU / CameraInfo 改由 ros_side.py 读：", "、".join(sorted(self.topics)))
        threading.Thread(target=self._read, args=(process, errors), daemon=True).start()

    def _kill_locked(self):
        process, self.process = self.process, None
        if process is None:
            return
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()

    def _read(self, process, errors):
        for line in process.stdout:
            try:
                message = json.loads(line)
            except ValueError:
                continue
            try:
                self.worker.on_side(message)
            except Exception as exc:  # one odd line does not end the reading
                log("处理 ros_side.py 的输出出错：", repr(exc))
        process.wait()
        process.stdout.close()
        with self.lock:
            if process is not self.process or self.stopped:
                errors.close()
                return
        errors.seek(0)
        reason = errors.read().decode(errors="replace").strip()
        errors.close()
        log("ros_side.py 退出（%s），2 秒后重启" % (reason.splitlines()[-1] if reason else process.returncode))
        time.sleep(2)
        with self.lock:
            if process is self.process and not self.stopped:
                self._start_locked()


class RosWorker:
    """Insight9's topics: those the board itself needs (`local`: head frames,
    CameraInfo, VIO and IMU, for recording) and those the capture host wants
    streamed (`forward`). Subscriptions follow both within a second (bound once
    a publisher is visible, dropped once no longer wanted) without touching the
    DDS participant. The participant is rebuilt only for another
    ROS_DOMAIN_ID, when the interface addresses changed while data has been
    missing for 5 s (DDS scans interfaces only when a participant is created),
    or every 30 s while wanted data stays missing. With nothing wanted there is
    no participant at all."""

    def __init__(self, edge):
        self.edge = edge
        self.lock = threading.Lock()
        self.forward, self.local, self.subscribe_all, self.domain = {}, {}, False, 0
        self.tf_target, self.tf_sources = None, set()
        self.imu_frames = set()
        self.restart, self.stop, self.resend = threading.Event(), threading.Event(), threading.Event()
        self.last_data = 0.0
        self.session_started = 0.0  # when the current DDS participant was created
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def configure(self, forward, local, domain, subscribe_all, tf_target, tf_sources):
        with self.lock:
            self.forward, self.local = dict(forward), dict(local)
            self.subscribe_all = bool(subscribe_all)
            self.tf_target, self.tf_sources = tf_target, set(tf_sources)
            domain_changed = domain != self.domain
            self.domain = domain
        if domain_changed:
            self.restart.set()

    def plan(self):
        with self.lock:
            return {**self.local, **self.forward}

    def wanted(self):
        with self.lock:
            return bool(self.forward) or bool(self.local) or self.subscribe_all

    def close(self):
        self.stop.set()
        self.thread.join(5)

    def _run(self):
        while not self.stop.is_set():
            if not self.wanted():
                self.stop.wait(0.5)
                continue
            self.restart.clear()
            try:
                self._session()
            except ImportError as exc:
                self.edge.state("ros", "disconnected", "板子没有 ROS2 环境（需先 source /opt/tros/humble/setup.bash）: %s" % exc)
                self.stop.wait(5)
            except Exception as exc:
                self.edge.state("ros", "disconnected", "ROS2 出错: %r" % exc)
                self.stop.wait(2)

    def on_side(self, message):
        """A line from ros_side.py, handled as _callback() handles the topic's
        own messages: an IMU mean (every 0.1 s) to HeadState and, when the
        host wants that topic, to the host as one Imu sample; a CameraInfo
        (on change, else once a second) to both the same way."""
        now = self.last_data = time.monotonic()
        topic = message.get("topic")
        with self.lock:
            forward = topic in self.forward or self.subscribe_all
            local = self.local.get(topic)
            role = self.forward.get(topic) or local or "auto"
        edge = self.edge
        header = {"type": "ros", "topic": topic, "role": role, "t": now}
        if message.get("type") == "imu":
            frame = message.get("frame_id", "")
            self.imu_frames.add(frame)
            edge.count("ros:" + topic, 0, int(message.get("n") or 0))
            if message.get("a") is None:
                return  # nothing at rest in these 0.1 s
            header.update(msg="Imu", stamp_ns=message.get("stamp_ns", 0), frame_id=frame, a=message["a"],
                          w=[0.0, 0.0, 0.0], q=[0.0, 0.0, 0.0, 1.0], n_rest=message.get("n_rest", 1))
            if local:
                edge.on_local(local, header, b"", now)
            if forward:
                edge.link.send(header, key="ros:" + topic, droppable=False)
        elif message.get("type") == "info":
            header.update(msg="CameraInfo", **(message.get("info") or {}))
            if local:
                edge.on_local(local, header, b"", now)
            if forward:
                edge.link.send(header, droppable=False)

    def _waiting(self, text):
        """The "connecting" message, with what InsightGuard found out or did."""
        note = self.edge.insight_note
        return text + ("；" + note if note else "")

    def _callback(self, topic, role, type_name):
        edge, key, short = self.edge, "ros:" + topic, type_name.rsplit("/", 1)[-1]
        info_last = {"t": 0.0, "body": None}

        def receive(msg):
            now = self.last_data = time.monotonic()
            with self.lock:
                forward = topic in self.forward or self.subscribe_all
                local = self.local.get(topic)
            header = {"type": "ros", "topic": topic, "role": role, "msg": short, "t": now}
            if hasattr(msg, "header"):
                header["stamp_ns"] = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                header["frame_id"] = msg.header.frame_id
            payload = b""
            if short == "CompressedImage":
                header["format"] = msg.format
                payload = bytes(msg.data)
            elif short == "Image":
                header.update(
                    height=msg.height, width=msg.width, encoding=msg.encoding, step=msg.step, is_bigendian=msg.is_bigendian
                )
                payload = bytes(msg.data)
            elif short == "CameraInfo":
                body = dict(
                    width=msg.width,
                    height=msg.height,
                    distortion_model=msg.distortion_model,
                    d=[float(x) for x in msg.d],
                    k=[float(x) for x in msg.k],
                    r=[float(x) for x in msg.r],
                    p=[float(x) for x in msg.p],
                )
                header.update(body)
                if local:
                    edge.on_local(local, header, payload, now)
                # Comes with every frame and only its stamp changes: forwarded
                # when it changes, otherwise once a second.
                if not forward or (body == info_last["body"] and now - info_last["t"] < 1.0):
                    return
                info_last.update(t=now, body=body)
                edge.link.send(header, droppable=False)
                return
            elif short == "Imu":
                header.update(a=_xyz(msg.linear_acceleration), w=_xyz(msg.angular_velocity), q=_xyzw(msg.orientation))
                self.imu_frames.add(msg.header.frame_id)
            elif short == "PoseStamped":
                header.update(p=_xyz(msg.pose.position), q=_xyzw(msg.pose.orientation))
            elif short == "Odometry":
                header.update(
                    p=_xyz(msg.pose.pose.position), q=_xyzw(msg.pose.pose.orientation), child_frame_id=msg.child_frame_id
                )
            edge.count(key, len(payload))
            if local:
                edge.on_local(local, header, payload, now)
            if forward:
                edge.link.send(header, payload, key=key, droppable=type_name in IMAGE_TYPES)

        return receive

    def _session(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener

        edge = self.edge
        with self.lock:
            domain = self.domain
        context = rclpy.Context()
        try:
            rclpy.init(context=context, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
        except TypeError:  # an rclpy without domain_id
            os.environ["ROS_DOMAIN_ID"] = str(domain)
            rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
        node = Node("insight_edge", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        tf = Buffer()
        listener = TransformListener(tf, node, spin_thread=False)
        # VIO keeps 50 samples (0.5 s at 100 Hz) like sources.py, so a busy
        # moment does not lose the samples frames are looked up against.
        vio_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        bound, tf_last = {}, {}  # topic -> (subscription, role); (target, source) -> (value, sent)
        side = SideTopics(self, domain)
        self.session_started = time.monotonic()
        edge.state("ros", "connecting", self._waiting("等待 Insight9 话题（ROS_DOMAIN_ID=%d）" % domain))
        log("ROS2 参与者已创建，ROS_DOMAIN_ID=%d" % domain)

        def bind():
            plan = self.plan()
            with self.lock:
                subscribe_all = self.subscribe_all
            graph = node.get_topic_names_and_types()
            types = dict(graph)
            if subscribe_all:  # probe: everything of a supported type
                for name, names in graph:
                    if name not in plan and any(x in SUPPORTED_TYPES for x in names):
                        plan[name] = "auto"
            # IMU and CameraInfo go to ros_side.py (all in this process while probing).
            off = {}
            for topic, role in ({} if subscribe_all else plan).items():
                known = [x for x in types.get(topic, []) if x in SUPPORTED_TYPES]
                type_name = known[0] if known else SIDE_ROLES.get(role)
                if type_name in SIDE_TYPES:
                    off[topic] = type_name
            side.update(off)
            for topic in [t for t, (_, role) in bound.items() if plan.get(t) != role or t in off]:
                node.destroy_subscription(bound.pop(topic)[0])
                log("取消订阅", topic)
            for topic, role in plan.items():
                if topic in bound or topic in off or not node.get_publishers_info_by_topic(topic):
                    continue
                type_name = next((x for x in types.get(topic, []) if x in SUPPORTED_TYPES), None)
                if type_name is None:
                    continue
                subscription = node.create_subscription(
                    _msg_class(type_name),
                    topic,
                    self._callback(topic, role, type_name),
                    vio_qos if role == "vio_topic" else qos_profile_sensor_data,
                )
                bound[topic] = (subscription, role)
                log("订阅", topic, type_name)
            if (bound or off) and time.monotonic() - self.last_data < 2:
                edge.state("ros", "ready", "")

        def report_graph():
            topics = [[name, names, node.count_publishers(name)] for name, names in node.get_topic_names_and_types()]
            edge.graph = {"type": "graph", "domain": domain, "topics": topics, "frames": tf.all_frames_as_yaml()}
            edge.link.send(edge.graph, droppable=False)

        def report_tf():
            if self.resend.is_set():  # a host just connected: send everything now
                self.resend.clear()
                tf_last.clear()
            with self.lock:
                target = self.tf_target
                sources = set(self.tf_sources) | {f for f in self.imu_frames if f}
            if not target:
                return
            now = time.monotonic()
            for source in sources - {target}:
                try:
                    value = tf.lookup_transform(target, source, Time()).transform
                except Exception:
                    continue
                result = (_xyz(value.translation), _xyzw(value.rotation))
                edge.head.on_tf(target, source, result[0], result[1])
                old = tf_last.get((target, source))
                if old is None or old[0] != result or now - old[1] > 5:
                    tf_last[(target, source)] = (result, now)
                    edge.link.send(
                        {"type": "tf", "target": target, "source": source, "t": now,
                         "translation": result[0], "rotation": result[1]},
                        droppable=False,
                    )

        node.create_timer(1.0, bind)
        node.create_timer(2.0, report_graph)
        node.create_timer(1.0, report_tf)
        started = checked = time.monotonic()
        built = current = interface_addresses()
        changed_at = started
        try:
            while not self.stop.is_set() and not self.restart.is_set():
                executor.spin_once(timeout_sec=0.1)
                now = time.monotonic()
                if now - checked < 1:
                    continue
                checked = now
                if not self.wanted():
                    edge.state("ros", "stopped", "没有需要的 Insight9 话题")
                    break
                try:
                    latest = interface_addresses()
                except OSError:
                    latest = current
                if latest != current:
                    current, changed_at = latest, now
                stale = now - max(self.last_data, started) > 5
                if stale:
                    waiting = (
                        "Insight9 数据中断，等待恢复"
                        if self.last_data > started
                        else "等待 Insight9 话题（ROS_DOMAIN_ID=%d）" % domain
                    )
                    edge.state("ros", "connecting", self._waiting(waiting))
                if stale and current != built and now - changed_at >= 3:
                    log("网卡地址有变化且数据已中断，重建 ROS2 参与者")
                    break
                if stale and now - max(self.last_data, started) > 30:
                    log("30 秒没收到 Insight9 数据，重建 ROS2 参与者")
                    break
        finally:
            side.stop()
            try:
                listener.unregister()
            except Exception:
                pass
            node.destroy_node()
            context.try_shutdown()
            log("ROS2 参与者已关闭")


class InsightGuard:
    """Insight9 over the HTTP API its own web page uses (insight_api): the
    capture host's Insight9 panel (status(), manual()) and getting Insight9
    publishing again without anyone pulling its power (check()).

    Insight9 can keep its USB network and web page up while its camera
    pipeline is stopped ("Device Sleep" on that page): it answers ping and
    publishes nothing, on any ROS_DOMAIN_ID. Once the board's wanted Insight9
    data has been missing for CHECK_S, check() asks the camera, at most every
    10 s, and in this order:
      - a ROS_DOMAIN_ID other than the board's: the board switches to it;
      - asleep: wake it (POST /api/insight-start);
      - awake, yet a DDS participant created after the data stopped has not
        seen any of its topics for RESTART_S: restart its pipeline once
        (insight-stop, insight-start), then reboot it (POST /api/reboot, at
        most every REBOOT_EVERY_S), then ask for a power cycle.
    After each step it waits WAIT_S for the data. Topics that are visible but
    carry no data are left to RosWorker (it rebuilds the participant). Put to
    sleep from the page, Insight9 stays asleep until woken there (or until its
    data flows again). What it finds or does goes into the "ros" state (the
    capture host's page) and the log. --insight-guard wake only wakes it; off
    leaves it alone (the page's buttons still work)."""

    CHECK_S = 15.0
    RESTART_S = 60.0
    WAIT_S = {"domain": 30.0, "wake": 45.0, "restart": 60.0, "reboot": 180.0}
    REBOOT_EVERY_S = 900.0

    def __init__(self, edge, mode):
        self.edge, self.mode = edge, mode
        self.lock = threading.Lock()  # check() and manual() one at a time
        self.started = time.monotonic()
        self.action, self.acted, self.asked = None, 0.0, 0.0
        self.restarted, self.rebooted, self.paused = False, -1e9, False
        if mode != "off":
            threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            time.sleep(2)
            try:
                with self.lock:
                    self.check()
            except Exception as exc:  # the guard must outlive any surprise
                log("Insight9 检查出错：%r" % exc)

    def note(self, text):
        if text != self.edge.insight_note:
            self.edge.insight_note = text
            if text:
                log("Insight9：" + text)

    def act(self, action, text):
        self.action, self.acted = action, time.monotonic()
        self.note(text)

    @staticmethod
    def locate():
        """(Insight9's address, None), or (None, why it cannot be reached)."""
        link = insight_link()
        if link is None:
            return None, "USB 上找不到 Insight9 的网卡：检查 Insight9 的 USB 线和外接电源"
        if not link["address"]:
            return None, "Insight9 网卡 %s 没有 IP：NetworkManager 的 ego-insight-usb 连接没生效" % link["interface"]
        octets = link["address"].split(".")
        if link["subnet"] and octets[:3] != ["169", "254", str(link["subnet"])]:
            return None, "Insight9 用的是 169.254.%d.x 网段，板子网卡却是 %s：两边要在同一网段" % (
                link["subnet"], link["address"])
        return ".".join(octets[:3] + ["1"]), None

    def check(self):
        edge, ros, now = self.edge, self.edge.ros, time.monotonic()
        flowing = now - ros.last_data < 3
        if self.paused:  # put to sleep from the page: leave it, unless it was woken some other way
            if not (flowing and ros.last_data > self.acted + 5):
                return
            self.paused = False
        quiet_since = max(ros.last_data, self.started)
        if not ros.wanted() or flowing:
            if self.action and ros.wanted():
                log("Insight9 数据已恢复")
            self.action, self.restarted = None, False
            self.note("")
            return
        if now - quiet_since < self.CHECK_S or now - self.asked < 10:
            return
        if self.action and now - self.acted < self.WAIT_S.get(self.action, 0):
            return
        self.asked = now
        camera, problem = self.locate()
        if camera is None:
            return self.note(problem)
        try:
            awake = (insight_api(camera, "/api/insight-status").get("data") or {}).get("enabled")
        except Exception as exc:
            return self.note("连不上 Insight9 的接口 http://%s（%s），它可能还在开机" % (camera, exc))
        domain = self._domain(camera)
        if domain is not None and domain != ros.domain:
            log("Insight9 用的是 ROS_DOMAIN_ID=%d，板子在 %d：改用 %d" % (domain, ros.domain, domain))
            edge.camera_domain = domain
            edge.reconfigure()
            return self.act("domain", "Insight9 用的是 ROS_DOMAIN_ID=%d，已改用这个域" % domain)
        if awake is False:
            self._post(camera, "/api/insight-start")
            return self.act("wake", "Insight9 在休眠，已把它唤醒，等它出数据")
        if self.mode != "full":
            return self.note("Insight9 醒着，但收不到它的数据")
        if self._visible(camera):
            return self.note("能看到 Insight9 的话题，但收不到数据")
        fresh = quiet_since <= ros.session_started <= now - 8  # a participant made after the data stopped
        if now - quiet_since < self.RESTART_S or not fresh:
            if not self.restarted:  # past that, keep saying what was done
                self.note("Insight9 醒着，但还看不到它的话题")
            return
        if not self.restarted:
            self.restarted = True
            self._post(camera, "/api/insight-stop")
            time.sleep(3)
            self._post(camera, "/api/insight-start")
            return self.act("restart", "Insight9 醒着却不发话题，已重启它的相机程序")
        if now - self.rebooted >= self.REBOOT_EVERY_S:
            self.rebooted = now
            self._post(camera, "/api/reboot")
            return self.act("reboot", "重启相机程序后 Insight9 仍不发话题，已让它整机重启（约 1～2 分钟）")
        self.note("Insight9 整机重启后仍不发话题：请把它的 USB 线和外接电源都拔掉，5 秒后插回")

    def status(self):
        """What the page's Insight9 panel shows: the camera's own answers
        (camera program on or off, ROS_DOMAIN_ID, topic prefix, version,
        temperature, uptime) and what the board found or did about it."""
        edge, ros, now = self.edge, self.edge.ros, time.monotonic()
        result = {
            "note": edge.insight_note,
            "paused": self.paused,
            "guard": self.mode,
            "board_domain": ros.domain,
            "data_age_s": round(now - ros.last_data, 1) if ros.last_data else None,
            "link": insight_link(),
        }
        camera, problem = self.locate()
        result["camera"] = camera
        if camera is None:
            result["error"] = problem
            return result
        try:
            result["enabled"] = self._get(camera, "/api/insight-status").get("enabled")
        except Exception as exc:
            result["error"] = "连不上 Insight9 的接口 http://%s（%s），它可能还在开机" % (camera, exc)
            return result
        details = {}
        for key, path in (
            ("domain", "/api/ros-domain-id"),
            ("config", "/api/camera-config"),
            ("version", "/api/version"),
            ("system", "/api/system-info"),
            ("dds", "/api/dds-type"),
        ):
            try:
                details[key] = self._get(camera, path)
            except Exception:
                details[key] = {}
        try:
            result["domain"] = int(details["domain"].get("rosDomainId"))
        except (TypeError, ValueError):
            result["domain"] = None
        config = details["config"]
        parts = [str(config.get(key) or "").strip("/") for key in ("cameraNamespace", "cameraName")]
        result["prefix"] = "/" + "/".join(p for p in parts if p) + "/" if any(parts) else None
        result["node"] = config.get("nodeName")
        result["version"] = details["version"].get("version")
        result["temperature_c"] = details["system"].get("temperature")
        result["uptime_h"] = details["system"].get("uptimeHours")
        result["dds"] = details["dds"].get("ddsType")
        return result

    def manual(self, action):
        """A button on the capture host's page. Returns what was done, or
        raises with why not. Sleep, restart and reboot are refused while
        recording (the recording would lose its head data)."""
        if action == "refresh":
            return "已刷新"
        if action not in ("wake", "sleep", "restart", "reboot"):
            raise ValueError("未知的 Insight9 操作：%s" % action)
        if action != "wake" and self.edge.recorder.active is not None:
            raise ValueError("板子正在录制：先停止录制，再让 Insight9 休眠或重启")
        camera, problem = self.locate()
        if camera is None:
            raise ValueError(problem)
        with self.lock:
            if action == "wake":
                self.paused = False
                if self._enabled(camera):
                    return "Insight9 的相机程序已经在运行，不用唤醒；板子收不到它的数据时点「重启相机程序」"
                self._switch(camera, True)
                self.act("wake", "已在页面上唤醒 Insight9，等它出数据")
                return "已唤醒 Insight9（启动它的相机程序），几秒后出数据"
            if action == "sleep":
                self._switch(camera, False)
                self.paused = True
                self.act("sleep", "已在页面上让 Insight9 休眠，板子不会自动唤醒它：在页面上点「唤醒」恢复")
                return "Insight9 已休眠（相机程序已停止）"
            if action == "restart":
                self.paused = False
                self._switch(camera, False)
                time.sleep(3)
                self._switch(camera, True)
                self.act("restart", "已在页面上重启 Insight9 的相机程序，等它出数据")
                return "已重启 Insight9 的相机程序，几秒后出数据"
            self.paused = False
            self.rebooted = time.monotonic()
            self._post(camera, "/api/reboot")  # it may drop the connection while it goes down
            self.act("reboot", "已在页面上让 Insight9 整机重启（约 1～2 分钟）")
            return "Insight9 正在整机重启，约 1～2 分钟后恢复"

    def _enabled(self, camera):
        """Whether Insight9's camera program runs (None: no answer)."""
        try:
            enabled = self._get(camera, "/api/insight-status").get("enabled")
        except Exception:
            return None
        return enabled if isinstance(enabled, bool) else None

    def _switch(self, camera, on):
        """Start (on) or stop the camera program for the page. Insight9 refuses
        to start one that runs ("Insight service is already running"): already
        as asked is fine, anything else is the page's error."""
        try:
            self._post(camera, "/api/insight-start" if on else "/api/insight-stop", check=True)
        except ValueError:
            if self._enabled(camera) is not on:
                raise

    @staticmethod
    def _get(camera, path):
        """A GET's "data" (some answers have none: then the whole reply)."""
        body = insight_api(camera, path, timeout=3.0)
        data = body.get("data")
        return data if isinstance(data, dict) else body

    @staticmethod
    def _domain(camera):
        try:
            domain = int((insight_api(camera, "/api/ros-domain-id").get("data") or {}).get("rosDomainId"))
        except Exception:
            return None
        return domain if 0 <= domain <= 232 else None

    def _visible(self, camera):
        """Some topic under the camera's prefix (/c1/camera/) has a publisher
        in the current participant's graph."""
        graph = self.edge.graph or {}
        if graph.get("domain") != self.edge.ros.domain:
            return False
        prefix = self._prefix(camera)
        return any(name.startswith(prefix) and count for name, _types, count in graph.get("topics", []))

    def _prefix(self, camera):
        try:
            data = insight_api(camera, "/api/camera-config").get("data") or {}
            parts = [str(data.get(key) or "").strip("/") for key in ("cameraNamespace", "cameraName")]
            if any(parts):
                return "/" + "/".join(p for p in parts if p) + "/"
        except Exception:
            pass
        topic = next(iter(sorted(self.edge.ros.plan())), "/")  # e.g. /c1/camera/color/image_raw
        return topic.rsplit("/", 2)[0] + "/"

    @staticmethod
    def _post(camera, path, check=False):
        """POST {} to Insight9; with check, a failure raises (for the page)."""
        try:
            reply = insight_api(camera, path, post=True, timeout=15)
        except Exception as exc:  # /api/reboot may drop the connection while it goes down
            log("Insight9 %s 没有正常返回：%r" % (path, exc))
            if check:
                raise ValueError("Insight9 %s 失败：%s" % (path, exc)) from exc
            return
        log("Insight9 %s：%s" % (path, reply.get("message") or ("成功" if reply.get("success") else reply)))
        if check and reply.get("success") is False:
            raise ValueError("Insight9 拒绝了 %s：%s" % (path, reply.get("message") or reply))


# ============================== session copies ==============================
class SyncServer:
    """Port 8766: capture hosts list the board's sessions, copy their files
    (streamed in 1 MB chunks with a SHA-256 at the end, so a copy is checked
    end to end) and mark them copied. A session still recording is never
    served."""

    CHUNK = 1 << 20

    def __init__(self, edge, port, allowed):
        self.edge, self.port, self.allowed = edge, port, allowed
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("0.0.0.0", self.port))
        server.listen(4)
        while True:
            conn, addr = server.accept()
            if not allowed_peer(self.allowed, addr[0]):
                conn.close()
                continue
            threading.Thread(target=self._serve, args=(conn, addr[0]), daemon=True).start()

    def _send(self, conn, header, payload=b""):
        prefix, payload = encode(header, payload)
        conn.sendall(prefix)
        if payload:
            conn.sendall(payload)

    def _serve(self, conn, peer):
        recorder = self.edge.recorder
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, struct.pack("ll", 30, 0))
        try:
            while True:
                header, _ = read_message(conn)
                kind = header.get("type")
                try:
                    if kind == "list":
                        self._send(conn, {"type": "sessions", "board": self.edge.store.board_id,
                                          "sessions": recorder.sessions()})
                    elif kind == "get":
                        path = recorder.path(header.get("session"), header.get("file"))
                        if path.name == "capture.sqlite3":
                            recorder.settle(path)
                        digest = hashlib.sha256()
                        with open(path, "rb") as f:
                            before = os.fstat(f.fileno())
                            size = before.st_size
                            self._send(conn, {"type": "file", "size": size})
                            left = size
                            while left > 0:
                                chunk = f.read(min(self.CHUNK, left))
                                if not chunk:
                                    raise OSError("文件读取不完整")
                                digest.update(chunk)
                                left -= len(chunk)
                                self._send(conn, {"type": "chunk"}, chunk)
                            after = os.fstat(f.fileno())
                        # The hash covers what was read: a file written to meanwhile would
                        # still "verify" on the host, so a change is refused here.
                        if (after.st_size, after.st_mtime_ns) != (before.st_size, before.st_mtime_ns):
                            raise OSError("%s 在拷贝过程中被改动了，稍后重拷" % path.name)
                        self._send(conn, {"type": "file_end", "sha256": digest.hexdigest()})
                    elif kind == "mark":
                        recorder.mark_synced(header.get("session"), header.get("by") or peer)
                        log("录制 %s 已同步到 %s" % (header.get("session"), header.get("by") or peer))
                        self._send(conn, {"type": "ok"})
                    else:
                        self._send(conn, {"type": "error", "message": "未知请求"})
                except (ValueError, OSError) as exc:
                    self._send(conn, {"type": "error", "message": str(exc)})
        except (OSError, ConnectionError, ValueError):
            pass
        finally:
            conn.close()


class ControlServer:
    """127.0.0.1:8767, for edge_ctl.py on the board: one JSON object per line
    each way. Commands: status, start [label], stop, list, prune."""

    def __init__(self, edge, port):
        edge_ref = edge

        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                for line in self.rfile:
                    try:
                        request = json.loads(line)
                        reply = edge_ref.control(request)
                    except Exception as exc:
                        reply = {"ok": False, "error": str(exc) or type(exc).__name__}
                    self.wfile.write((json.dumps(reply, ensure_ascii=False) + "\n").encode())
                    self.wfile.flush()

        socketserver.ThreadingTCPServer.allow_reuse_address = True
        self.server = socketserver.ThreadingTCPServer(("127.0.0.1", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()


# ============================== main ==============================
def _cpu_times():
    with open("/proc/stat") as f:
        values = [int(x) for x in f.readline().split()[1:]]
    return sum(values), values[3] + values[4]  # total, idle + iowait


def _temperature():
    temps = []
    for zone in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
        try:
            temps.append(int(zone.read_text()) / 1000)
        except (OSError, ValueError):
            pass
    return max(temps) if temps else None


class Edge:
    def __init__(self, args):
        self.states, self.graph = {}, None
        self.counts = defaultdict(lambda: [0, 0])  # key -> [received, bytes]
        self.uvc, self.serial = {}, {}
        self.config_lock = threading.Lock()
        # What the connected capture host asked for: topics to stream, and
        # (probe on a board without a stored configuration) devices.
        self.host = {"forward": {}, "head": {}, "subscribe_all": False, "devices": None, "domain": None}
        self.store = BoardStore(STORE)
        self.head = HeadState()
        self.recorder = Recorder(self, args.record_dir, args.min_free_gb * 1e9, args.stop_free_gb * 1e9)
        self.insight_note = ""  # what InsightGuard last found out or did ("" while data flows)
        self.camera_domain = None  # the ROS_DOMAIN_ID Insight9 itself reported, when it differed
        self.ros = RosWorker(self)  # idle until configured, so it can come before the Link
        self.insight = InsightGuard(self, getattr(args, "insight_guard", "full"))
        self.link = Link(
            args.port, args.max_queue_mb * 1e6, self.on_message, self.on_connect, self.on_disconnect, args.allowed
        )
        self.sync = SyncServer(self, args.sync_port, args.allowed)
        self.control_server = ControlServer(self, args.control_port)
        log("板子 %s，录制目录 %s" % (self.store.board_id, self.recorder.root))
        if self.store.config is None:
            log("还没有采集配置：等笔记本连上来下发")
        self.reconfigure()
        threading.Thread(target=self._heartbeat, daemon=True).start()
        threading.Thread(target=self._stats, daemon=True).start()
        threading.Thread(target=self._insight_loop, daemon=True).start()

    def count(self, key, size, n=1):
        entry = self.counts[key]
        entry[0] += n
        entry[1] += size

    def state(self, key, state, message="", device=None):
        value = {"state": state, "message": message, "device": device}
        if self.states.get(key) == value:
            return
        self.states[key] = value
        log("[%s] %s %s" % (key, state, message))
        self.link.send(dict(type="state", key=key, **value), droppable=False)

    # ---- configuration
    def reconfigure(self):
        """Devices and topics from the stored configuration (what this board
        records), plus what the connected host wants streamed. Devices do not
        change during a recording; they follow once it stops."""
        with self.config_lock:
            config = self.store.config or {}
            devices_wanted = {"rgb": config.get("rgb", []), "serial": config.get("serial", [])}
            if self.store.config is None and self.host["devices"] is not None:
                devices_wanted = self.host["devices"]
            if self.recorder.active is None:
                self._apply_devices(devices_wanted["rgb"], devices_wanted["serial"])
            head = config.get("head", {})
            self.head.configure(head)
            local = {head[k]: k for k in ("image_topic", "info_topic", "vio_topic") if head.get(k)}
            if self.stereo_recording():
                for key in ("left_topic", "right_topic", "left_info_topic", "right_info_topic"):
                    local[head[key]] = key
            if head.get("vio_topic") or head.get("imu_topic"):
                imu_topic = head.get("imu_topic") or head["vio_topic"].rsplit("/", 1)[0] + "/imu"
                local[imu_topic] = "imu_topic"
            for item in config.get("rgb", []):
                if item.get("topic") and not item.get("device"):
                    local[item["topic"]] = "rgb:" + item["name"]
            host_head = self.host["head"]
            # A probe's explicit domain, else the one Insight9 says it uses, else the configured one.
            domain = next(
                x for x in (self.host["domain"], self.camera_domain, int(config.get("ros_domain_id", 0))) if x is not None
            )
            tf_target = head.get("imu_frame") or host_head.get("imu_frame")
            tf_sources = {
                x[k] for x in (head, host_head) for k in ("rgb_frame", "left_frame", "right_frame", "physical_imu_frame") if x.get(k)
            }
            self.ros.configure(self.host["forward"], local, domain, self.host["subscribe_all"], tf_target, tf_sources)

    STEREO_KEYS = ("left_topic", "right_topic", "left_info_topic", "right_info_topic", "left_frame")

    def stereo_recording(self):
        """Whether recordings here include the infrared pair: the host that
        configured this board tracks on it (head.tracking "stereo")."""
        head = (self.store.config or {}).get("head") or {}
        return head.get("tracking") == "stereo" and all(head.get(key) for key in self.STEREO_KEYS)

    def _apply_devices(self, rgb, serial):
        wanted = {x["name"]: x for x in rgb if x.get("device")}
        for name in list(self.uvc):
            if self.uvc[name].item != wanted.get(name):
                self.uvc.pop(name).close()
                self.states.pop("image/" + name, None)
        for name, item in wanted.items():
            if name not in self.uvc:
                self.uvc[name] = UvcWorker(self, item)
        wanted_serial = {i: x for i, x in enumerate(serial) if x.get("device")}
        for index in list(self.serial):
            if self.serial[index].item != wanted_serial.get(index):
                self.serial.pop(index).close()
                self.states.pop("serial/%d" % index, None)
        for index, item in wanted_serial.items():
            if index not in self.serial:
                self.serial[index] = SerialWorker(self, index, item)

    def apply_config(self, config):
        capture_config = config.get("capture_config")
        if capture_config is not None:
            self.store.save(capture_config)  # what this board records from now on
        head = config.get("head") or {}
        forward = {head[key]: key for key in HEAD_ROLES if head.get(key)}
        rgb, serial = config.get("rgb", []), config.get("serial", [])
        for item in (rgb if isinstance(rgb, list) else []):
            if item.get("topic") and not item.get("device"):
                forward[item["topic"]] = "rgb:" + item["name"]
        devices_wanted = None
        if capture_config is None and (rgb or serial):
            # A probe (edge_probe.py): its devices are used only while this
            # board has no stored configuration and only while it is connected.
            if rgb == "auto" or serial == "auto":
                auto_rgb, auto_serial = auto_devices(config.get("auto_rgb", {}))
                rgb = auto_rgb if rgb == "auto" else rgb
                serial = auto_serial if serial == "auto" else serial
            devices_wanted = {"rgb": rgb, "serial": serial}
        self.host = {
            "forward": forward,
            "head": head,
            "subscribe_all": bool(head.get("subscribe_all")),
            "devices": devices_wanted,
            "domain": None if capture_config is not None or "ros_domain_id" not in config else int(config["ros_domain_id"]),
        }
        self.reconfigure()
        log("配置已应用：%d 路 USB 相机，%d 个串口，%d 个 ROS 话题" % (len(self.uvc), len(self.serial), len(self.ros.plan())))
        self.link.send(
            {"type": "config_ack", "rgb": [w.item for w in self.uvc.values()], "serial": [w.item for w in self.serial.values()]},
            droppable=False,
        )

    # ---- recording
    def recording_problem(self):
        """Why a recording cannot start now (Capture.start()'s checks), or None."""
        config = self.store.config
        if not config:
            return "板子还没有采集配置：请先接一次笔记本工作台（会把配置存到板子上）"
        head, now = self.head, time.monotonic()
        if (
            now - head.last_image > 2
            or head.frame_rate() is None  # fit_grid needs it: ~0.5 s of head frames
            or head.calibration is None
            or head.imu_from_rgb is None
        ):
            return head.calibration_error or "等待 Insight9 RGB、CameraInfo 和 IMU→RGB 外参"
        if head.head.get("physical_imu_frame") and head.pose_from_imu is None:
            return "等待 VIO 跟踪帧与物理 IMU 之间的 TF 外参"
        if config.get("vio_enabled", True) and now - head.last_vio > 2:
            return "等待 Insight9 VIO"
        if head.gravity_up is None:
            return "等待 Insight9 IMU 重力方向"
        if self.stereo_recording() and (
            now - head.last_infrared > 2 or len(head.stereo_infos) < 2 or head.imu_from_left is None
        ):
            return "等待 Insight9 红外双目画面、两路红外 CameraInfo 和 IMU→左红外外参（双目定位要录红外图）"
        return opencv_missing()

    def session_meta(self, started_by):
        config = copy.deepcopy(self.store.config)
        insight9_fps = self.head.frame_rate()
        fps, tolerance = fit_grid(config, insight9_fps)
        grid = {
            "configured_fps": config.get("fps", 20),
            "configured_sync_tolerance_ms": config.get("sync_tolerance_ms", 40),
            "insight9_fps": None if insight9_fps is None else round(insight9_fps, 2),
            "fps": fps,
            "sync_tolerance_ms": tolerance,
        }
        if (fps, tolerance) != (grid["configured_fps"], grid["configured_sync_tolerance_ms"]):
            log("录制网格按 Insight9 实际 %s fps 定为 %d Hz、容差 %g ms（配置是 %s Hz、%s ms）" % (
                grid["insight9_fps"], fps, tolerance, grid["configured_fps"], grid["configured_sync_tolerance_ms"]))
        config["fps"], config["sync_tolerance_ms"] = fps, tolerance
        stereo = self.stereo_recording()
        tracking = "stereo" if stereo else "rgb"  # what pose_track.py solves on
        config.setdefault("head", {})["tracking"] = tracking
        meta = {
            "config": config,
            "started_unix_ns": time.time_ns(),
            "clock": "board_monotonic (RDK X5 recorder); USB RGB at V4L2 capture, other sources at board receive",
            "status": "recording",
            "calibration": self.head.calibration,
            "tracking": tracking,
            **camera_frames.recording_extrinsics(config["head"], self.head.imu_from_rgb, self.head.pose_from_imu),
            "gravity_up": self.head.gravity_up,
            "recorder": "edge",
            "started_by": started_by,
            "board": {"id": self.store.board_id, "host": socket.gethostname(), "agent_version": VERSION},
            "grid": grid,
        }
        if stereo:
            meta.update(stereo_infos=dict(self.head.stereo_infos), imu_from_left=self.head.imu_from_left)
        return meta

    def record_changed(self):
        self.link.send(dict(type="record_state", **self.recorder.state()), droppable=False)

    def on_local(self, role, header, payload, now):
        """A sample the board uses itself (recording, readiness)."""
        head = self.head
        if role == "image_topic":
            head.last_image = now
            head.on_head_frame(header.get("stamp_ns", 0), now)
            self.recorder.add_image("head", header, payload, now, header.get("stamp_ns", 0))
        elif role.startswith("rgb:"):
            self.recorder.add_image(role[4:], header, payload, now, header.get("stamp_ns", 0))
        elif role == "vio_topic":
            p, q = header.get("p") or [], header.get("q") or []
            if len(p) != 3 or len(q) != 4 or not _finite(p + q) or math.sqrt(sum(x * x for x in q)) < 1e-8:
                return  # sources.py drops these too
            head.last_vio = now
            self.recorder.vio(now)
            self.recorder.add(
                "vio", "head", now, header.get("stamp_ns", 0),
                json.dumps({"position": p, "quaternion_xyzw": q,
                            "frame_id": header.get("frame_id", ""),
                            "pose_frame": head.head.get("imu_frame")}, allow_nan=False).encode(),
            )
        elif role == "info_topic":
            head.on_info(header)
        elif role == "imu_topic":
            head.on_imu(header)
        elif role in ("left_topic", "right_topic"):
            head.last_infrared = now
            self.recorder.add_image(role.split("_")[0], header, payload, now, header.get("stamp_ns", 0), kind="infrared")
        elif role in ("left_info_topic", "right_info_topic"):
            head.on_stereo_info(role.split("_")[0], header)

    # ---- link
    def on_connect(self):
        """A host that just connected gets every current state, the ROS graph,
        the TF extrinsics, this board's device bindings and its recorder."""
        for key, value in list(self.states.items()):
            self.link.send(dict(type="state", key=key, **value), droppable=False)
        if self.graph:
            self.link.send(self.graph, droppable=False)
        config = self.store.config
        self.link.send(
            {
                "type": "board",
                "board_id": self.store.board_id,
                "bindings": None if config is None else {"rgb": config.get("rgb", []), "serial": config.get("serial", [])},
            },
            droppable=False,
        )
        self.record_changed()
        self.ros.resend.set()
        threading.Thread(target=self.push_insight, daemon=True).start()

    def on_disconnect(self):
        self.host = {"forward": {}, "head": {}, "subscribe_all": False, "devices": None, "domain": None}
        self.reconfigure()

    def on_message(self, header, payload):
        kind = header.get("type")
        if kind == "config":
            self.apply_config(header.get("config", {}))
        elif kind == "scan":
            self.link.send(
                {"type": "scan_result", "id": header.get("id"), "result": devices.scan_devices()}, droppable=False
            )
        elif kind == "serial_write":
            error = None
            try:
                worker = self.serial.get(int(header.get("index", -1)))
                if worker is None:
                    raise ValueError("串口未连接，无法发送命令")
                worker.write(header["line"])
            except Exception as exc:
                error = str(exc)
            self.link.send({"type": "write_result", "id": header.get("id"), "error": error}, droppable=False)
        elif kind == "insight_action":  # asks the camera: off the link's thread
            threading.Thread(target=self._insight_action, args=(header,), daemon=True).start()
        elif kind == "record_start":
            self._record_reply(kind, header)
        elif kind == "record_stop":  # waits until the buffered rows are on the card: off the link's thread
            threading.Thread(target=self._record_reply, args=(kind, header), daemon=True).start()

    def _record_reply(self, kind, header):
        reply = {"type": "record_result", "id": header.get("id")}
        try:
            if kind == "record_start":
                reply["name"] = self.recorder.start(header.get("label"), "host")
            else:
                reply["name"] = self.recorder.stop()
        except Exception as exc:
            reply["error"] = str(exc) or type(exc).__name__
        self.link.send(reply, droppable=False)

    def control(self, request):
        """edge_ctl.py's commands."""
        cmd = request.get("cmd")
        if cmd == "status":
            return {"ok": True, "board": self.store.board_id, **self.recorder.state(),
                    "problem": None if self.recorder.active else self.recording_problem(),
                    "host": self.link.peer if self.link.conn is not None else None,
                    "states": {k: v for k, v in self.states.items() if v["state"] != "ready"}}
        if cmd == "start":
            return {"ok": True, "name": self.recorder.start(request.get("label"), "board")}
        if cmd == "stop":
            return {"ok": True, "name": self.recorder.stop()}
        if cmd == "list":
            return {"ok": True, "sessions": self.recorder.sessions()}
        if cmd == "prune":
            return {"ok": True, "removed": self.recorder.prune()}
        raise ValueError("未知命令：%s" % cmd)

    def _heartbeat(self):
        while True:
            self.link.heartbeat()
            time.sleep(HEARTBEAT_S)

    def _stats(self):
        previous = _cpu_times()
        link, link_checked = None, 0.0
        while True:
            time.sleep(1)
            self.recorder.tick()
            current = _cpu_times()
            total, idle = current[0] - previous[0], current[1] - previous[1]
            previous = current
            if time.monotonic() - link_checked > 5:  # the cable's negotiated speed and duplex
                link_checked = time.monotonic()
                link = link_info(self.link.local) if self.link.conn is not None and self.link.local else None
            self.link.send(
                {
                    "type": "stats",
                    "t": time.monotonic(),
                    "version": VERSION,
                    "cpu_percent": round(100.0 * (total - idle) / total, 1) if total else None,
                    "load": os.getloadavg(),
                    "temperature_c": _temperature(),
                    "queue_mb": round(self.link.qbytes / 1e6, 2),
                    "received": {k: list(v) for k, v in list(self.counts.items())},
                    "sent": {k: list(v) for k, v in list(self.link.sent.items())},
                    "writes": self.link.writes,
                    "dropped": dict(self.link.dropped),
                    "link": link,
                },
                droppable=False,
            )
            self.record_changed()

    # ---- Insight9 (the page's panel)
    def push_insight(self):
        """Insight9's status (InsightGuard.status) to the connected host."""
        try:
            status = self.insight.status()
        except Exception as exc:
            status = {"error": "读取 Insight9 状态出错：%r" % exc}
        status.pop("type", None)
        self.link.send(dict(type="insight", **status), droppable=False)

    def _insight_loop(self):
        while True:
            time.sleep(5)
            if self.link.conn is not None:
                self.push_insight()

    def _insight_action(self, header):
        """A button on the page's Insight9 panel: wake, sleep, restart, reboot, refresh."""
        reply = {"type": "insight_result", "id": header.get("id")}
        try:
            reply["message"] = self.insight.manual(header.get("action"))
        except Exception as exc:
            reply["error"] = str(exc) or type(exc).__name__
        self.link.send(reply, droppable=False)
        self.push_insight()

    def close(self):
        if self.recorder.active is not None:
            self.recorder.stop(error="采集端退出，录制已结束")
        self.ros.close()
        for worker in list(self.uvc.values()) + list(self.serial.values()):
            worker.close()


def write_fastdds_profile(addresses):
    """DDS only on the listed addresses (default: loopback + Insight9's USB
    NIC), so same-named topics others publish on the office network in the
    same domain never mix in."""
    lines = "\n".join("        <address>%s</address>" % a.strip() for a in addresses if a.strip())
    xml = """<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>edge_udp</transport_id>
      <type>UDPv4</type>
      <receiveBufferSize>33554432</receiveBufferSize>
      <interfaceWhiteList>
%s
      </interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="insight_edge" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>edge_udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
""" % lines
    # In the running user's home, not /tmp: a copy another user left there
    # (say root, running an earlier version by hand) cannot be overwritten in
    # the sticky /tmp, and the service would fail to start.
    directory = Path.home() / ".cache" / "insight_edge"
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / "fastdds.xml"
    path.write_text(xml)
    return str(path)


def main():
    parser = argparse.ArgumentParser(description="RDK X5 采集端：采集、录制，并把数据推给笔记本")
    parser.add_argument("--port", type=int, default=8765, help="实时数据端口")
    parser.add_argument("--sync-port", type=int, default=8766, help="录制拷贝端口")
    parser.add_argument("--control-port", type=int, default=8767, help="本机控制端口（edge_ctl.py）")
    parser.add_argument("--record-dir", default="~/aruco-capture", help="录制保存目录")
    parser.add_argument("--min-free-gb", type=float, default=2.0, help="剩余空间少于这么多时不允许开始录制")
    parser.add_argument("--stop-free-gb", type=float, default=0.5, help="录制中剩余空间少于这么多时自动停止")
    parser.add_argument(
        "--max-queue-mb", type=float, default=64, help="发送积压上限，超过就丢图像（不丢 VIO / IMU / 编码器；不影响录制）"
    )
    parser.add_argument(
        "--dds-whitelist",
        default="127.0.0.1,169.254.10.2",
        help="ROS2/DDS 只用这些 IP（逗号分隔；none = 不限制）。默认本机 + Insight9 的 USB 网卡",
    )
    parser.add_argument(
        "--allow",
        default="192.168.127.0/24,127.0.0.0/8",
        help="只接受这些网段的电脑连接（逗号分隔；any = 不限）。默认网线直连的网段和板子自己",
    )
    parser.add_argument(
        "--insight-guard",
        choices=("full", "wake", "off"),
        default="full",
        help="Insight9 不出数据时：full = 唤醒，不行再重启它的相机程序、再整机重启；wake = 只唤醒；off = 不管",
    )
    args = parser.parse_args()
    args.allowed = (
        None
        if args.allow.strip().lower() == "any"
        else [ipaddress.ip_network(x.strip(), strict=False) for x in args.allow.split(",") if x.strip()]
    )
    if args.dds_whitelist.lower() != "none":
        if os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp") != "rmw_fastrtps_cpp":
            log("警告：RMW 不是 Fast DDS，DDS 白名单不会生效")
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = write_fastdds_profile(args.dds_whitelist.split(","))
        log("DDS 只使用：", args.dds_whitelist)
    # Camera pipes, encoder ports and the link each wait for the GIL after
    # every read or write; at 1 ms instead of 5 they wait a fifth as long.
    sys.setswitchinterval(SWITCH_INTERVAL_S)
    edge = Edge(args)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    while not stop.wait(1):
        pass
    log("正在退出…")
    edge.close()


if __name__ == "__main__":
    main()
