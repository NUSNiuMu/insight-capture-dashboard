"""Capture host side of the RDK X5 split ("edge" in capture.json).

The board runs edge_agent.py: it owns every device (Insight9 over ROS 2, the
USB fisheye cameras, the encoder serial ports) and records the sessions on its
own storage, with or without a capture host. This host:

* shows them live: the board stamps each sample with its own CLOCK_MONOTONIC
  and streams it over one TCP connection; this module maps board time onto
  this host's time.monotonic() (ClockMap) and hands every sample to Capture
  the way sources.py does with local devices, so live tracking and the page
  work as before. Capture itself never records in this mode.
* starts and stops the board's recordings from the page (start_recording /
  stop_recording); the board refuses for the same reasons Capture.start did.
* copies finished sessions over (EdgeSync, port 8766) after each stop and
  whenever the board is plugged in, so review, offline tracking (the board
  records no poses: pose_track.py computes them after the copy) and export
  work on local files as before.
* forwards the page's device scan, binding check and encoder calibration
  commands to the board. The board keeps its own device bindings and the
  capture configuration last sent from here, so it records on its own.

This host needs neither ROS nor any of the devices.

Times: where sources.py uses the time a sample reached this host (or, for a
USB camera, its V4L2 capture time), the board's time for it is used instead,
mapped to this host's clock: the ROS callback, the serial read, a camera
frame's kernel capture time. Samples are thus aligned on when the board got
them, not on when they crossed the network. ROS header stamps (Insight9's
clock) pass through untouched, as before.

Which Insight9 topics the board subscribes follows capture.config the way
sources.py binds them: the infrared pair only with stereo tracking, the IMU
only until gravity is known while VIO is on. A change is sent to the board
within half a second, and the board adjusts its subscriptions without
restarting anything.
"""

import copy
import hashlib
import json
import os
import shutil
import socket
import struct
import threading
import time
from collections import deque

import cv2
import numpy as np

from insight_capture.runtime.mapping.geometry import PoseSample, matrix_from_transform
from . import stereo_pose
from .capture import RawImage, raw_bgr_gray, spread
from .sources import _sync_device_template, handle_serial_line, validate_bindings

PROTOCOL = 3
CONNECT_TIMEOUT_S = 3
# The board sends a heartbeat every 100 ms: this long without any message
# means it is gone (or the cable is), and the connection is rebuilt.
SILENT_S = 5
RETRY_S = 2
# The live link is read through a buffer this big, so one recv takes in many
# messages: each recv lets the GIL go, and while the page's other threads are
# busy getting it back takes up to 5 ms (Python's switch interval). Three
# recvs per message used to cap the link at a few hundred messages/s.
READ_BUFFER = 4 << 20
PING_S = 1
HEAD_STATES = ("image/head", "vio/head", "stereo/head", "calibration", "edge")


def log(*args):
    print("[edge]", *args, flush=True)


def _encode(header, payload=b""):
    head = json.dumps(header, separators=(",", ":"), ensure_ascii=False).encode()
    return struct.pack("!II", len(head), len(payload)) + head + payload


def _read_exact(stream, n):
    """n bytes as a bytearray (writable, so numpy views of images are too),
    from a socket or a buffered reader over one (sock.makefile("rb"))."""
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    read = getattr(stream, "readinto", None) or stream.recv_into
    while got < n:
        k = read(view[got:])
        if not k:
            raise ConnectionError("板子关闭了连接")
        got += k
    return buf


def _read_message(sock):
    hlen, plen = struct.unpack("!II", _read_exact(sock, 8))
    header = json.loads(_read_exact(sock, hlen))
    return header, (_read_exact(sock, plen) if plen else b"")


class ClockMap:
    """Board CLOCK_MONOTONIC -> this host's time.monotonic().

    Each heartbeat gives d = arrival - board_t = offset + delay with delay >= 0
    (written to the board's socket at board_t). The smallest d over the last
    WINDOW_S seconds is the offset with the least delay in it; the window
    follows the two clocks' slow drift (tens of ppm: under 1 ms per 10 s).

    Worked example: heartbeats sent at board 100.000, 100.100 and 100.200
    arrive at 5100.0023, 5100.1009 and 5100.2041, so d = 5000.0023,
    5000.0009, 5000.0041 and the offset is 5000.0009. A camera frame taken at
    board 100.150 maps to 5100.1509. A mapped time is never later than the
    sample's own arrival."""

    WINDOW_S = 10.0

    def __init__(self):
        self.samples = deque()
        self.offset = None

    def reset(self):
        self.samples.clear()
        self.offset = None

    def observe(self, board_t, arrival):
        samples = self.samples
        samples.append((arrival, arrival - board_t))
        while arrival - samples[0][0] > self.WINDOW_S:
            samples.popleft()
        self.offset = min(d for _, d in samples)

    def local(self, board_t, arrival):
        offset = self.offset
        return arrival if offset is None else min(board_t + offset, arrival)


class EdgeLink:
    """The TCP connection to the board, rebuilt RETRY_S after it fails.
    handler(header, payload, arrival) runs on this link's thread for every
    data message; on_change(connected, message) on every connect / loss.
    Requests (scan, serial_write) wait for the reply carrying their id."""

    def __init__(self, host, port, handler, on_change):
        self.address = (host, port)
        self.handler, self.on_change = handler, on_change
        self.sock = None
        self.send_lock = threading.Lock()
        self.wait_lock = threading.Lock()
        self.waiting = {}  # request id -> [Event, reply header or None]
        self.next_id = 0
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="edge-link", daemon=True)

    @property
    def connected(self):
        return self.sock is not None

    def start(self):
        self.thread.start()

    def close(self):
        self.stop.set()
        sock = self.sock
        if sock is not None:
            self._shutdown(sock)
        if self.thread.is_alive() and threading.current_thread() is not self.thread:
            self.thread.join(3)

    def send(self, header, payload=b""):
        sock = self.sock
        if sock is None:
            return False
        try:
            with self.send_lock:
                sock.sendall(_encode(header, payload))
            return True
        except OSError:
            self._shutdown(sock)  # the reader sees it and reconnects
            return False

    def request(self, header, timeout):
        with self.wait_lock:
            self.next_id += 1
            rid = self.next_id
            waiter = self.waiting[rid] = [threading.Event(), None]
        try:
            if not self.send({**header, "id": rid}):
                raise OSError("板子未连接，请检查网线和板子上的 insight-edge 服务")
            if not waiter[0].wait(timeout):
                raise OSError("板子没有响应")
            if waiter[1] is None:
                raise OSError("与板子的连接中断")
            return waiter[1]
        finally:
            with self.wait_lock:
                self.waiting.pop(rid, None)

    def _resolve(self, header):
        with self.wait_lock:
            waiter = self.waiting.get(header.get("id"))
        if waiter is not None:
            waiter[1] = header
            waiter[0].set()

    def _fail_waiting(self):
        with self.wait_lock:
            waiters = list(self.waiting.values())
        for waiter in waiters:
            waiter[0].set()  # the reply stays None

    @staticmethod
    def _shutdown(sock):
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass

    def _notify(self, connected, message):
        try:
            self.on_change(connected, message)
        except Exception as exc:  # never let the page's bookkeeping end the link
            log("连接状态处理出错：", repr(exc))

    def _run(self):
        host, port = self.address
        while not self.stop.is_set():
            try:
                sock = socket.create_connection(self.address, timeout=CONNECT_TIMEOUT_S)
            except OSError as exc:
                self._notify(False, f"连不上板子 {host}:{port}（{exc.strerror or exc}），{RETRY_S} 秒后重试")
                self.stop.wait(RETRY_S)
                continue
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
            sock.settimeout(SILENT_S)
            reader = sock.makefile("rb", buffering=READ_BUFFER)
            self.sock = sock
            why = "连接关闭"
            log(f"已连接板子 {host}:{port}")
            try:
                self._notify(True, "")
                last_ping = 0.0
                while not self.stop.is_set():
                    hlen, plen = struct.unpack("!II", _read_exact(reader, 8))
                    header = json.loads(_read_exact(reader, hlen))
                    payload = _read_exact(reader, plen) if plen else b""
                    arrival = time.monotonic()
                    kind = header.get("type")
                    if kind in ("scan_result", "write_result", "record_result", "insight_result"):
                        self._resolve(header)
                    elif kind == "busy":
                        why = f"板子正被 {header.get('peer')} 使用（同一时间只服务一台电脑）"
                        break
                    else:
                        try:
                            self.handler(header, payload, arrival)
                        except Exception as exc:  # one bad sample does not end the link
                            log("处理板子消息出错：", kind, repr(exc))
                    if arrival - last_ping >= PING_S:
                        last_ping = arrival
                        self.send({"type": "ping", "t": arrival})
            except socket.timeout:
                why = f"{SILENT_S} 秒没有收到板子的数据"
            except (OSError, ConnectionError, ValueError) as exc:
                why = str(exc) or type(exc).__name__
            finally:
                self.sock = None
                try:
                    reader.close()
                except OSError:
                    pass
                self._shutdown(sock)
                self._fail_waiting()
            if not self.stop.is_set():
                log(f"与板子断开：{why}")
                self._notify(False, f"与板子 {host}:{port} 断开：{why}，{RETRY_S} 秒后重连")
                self.stop.wait(RETRY_S)


class EdgeSync:
    """Copies the board's finished sessions into this host's output folder:
    after a recording stops, when a board is plugged in, and every 30 s while
    one is connected (port 8766, its own connection, so live data keeps
    flowing).

    Each session is downloaded into <root>/.incoming/<name>, every file
    checked against the SHA-256 the board computed while sending it, moved
    into <root> with one rename (the page never sees half a session) and then
    marked copied on the board, so another capture host does not take it
    again. A session already here (same board, same start time) is only
    marked. Boards name sessions on their own: when a name here belongs to
    another session, the copy gets the board id appended."""

    def __init__(self, sources, host, port):
        self.sources, self.address = sources, (host, port)
        self.root = sources.capture.root
        self.wake, self.stop = threading.Event(), threading.Event()
        self.state = {"running": False, "current": None, "done": 0, "total": 0, "pending": 0, "synced": 0,
                      "error": None, "last": None}
        self.thread = threading.Thread(target=self._run, name="edge-sync", daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stop.set()
        self.wake.set()
        if self.thread.is_alive():
            self.thread.join(3)

    def trigger(self):
        self.wake.set()

    def status(self):
        state = dict(self.state)
        state["percent"] = round(100 * state["done"] / state["total"]) if state["total"] else None
        return state

    def _run(self):
        while not self.stop.is_set():
            self.wake.wait(30)
            self.wake.clear()
            if self.stop.is_set():
                continue
            capture = self.sources.capture
            if not self.sources.link.connected:
                # Nothing to retry with until the board is back (it then
                # copies at once): the last failure would only be a stale
                # message, e.g. space that has been freed since.
                if self.state["error"]:
                    self.state["error"] = None
                    capture.source_state("sync", "ready", "")
                continue
            try:
                self.state.update(running=True, error=None)
                self._sync_all()
                capture.source_state("sync", "ready", "")
            except (OSError, ConnectionError, ValueError) as exc:
                self.state["error"] = str(exc) or type(exc).__name__
                capture.source_state("sync", "invalid", f"从板子拷贝录制失败：{self.state['error']}，30 秒后重试")
                log("拷贝录制失败：", self.state["error"])
            finally:
                self.state.update(running=False, current=None, done=0, total=0)

    @staticmethod
    def _send(sock, header):
        sock.sendall(_encode(header))

    @staticmethod
    def _reply(sock, expected):
        header, payload = _read_message(sock)
        if header.get("type") == "error":
            raise ValueError(header.get("message") or "板子返回错误")
        if header.get("type") != expected:
            raise ValueError(f"板子回复异常：{header.get('type')}")
        return header, payload

    def _sync_all(self):
        with socket.create_connection(self.address, timeout=5) as sock:
            sock.settimeout(60)
            self._send(sock, {"type": "list"})
            listing, _ = self._reply(sock, "sessions")
            board = listing.get("board") or "board"
            todo = sorted(
                (s for s in listing.get("sessions", []) if s.get("status") == "stopped" and not s.get("synced")),
                key=lambda s: s.get("started_unix_ns") or 0,
            )
            self.state["pending"] = len(todo)
            for session in todo:
                if self.stop.is_set():
                    return
                target = self._target(session, board)
                if target is not None:
                    self._fetch(sock, session, target)
                self._send(sock, {"type": "mark", "session": session["name"], "by": socket.gethostname()})
                self._reply(sock, "ok")
                self.state["pending"] -= 1
                if target is not None:
                    self.state.update(synced=self.state["synced"] + 1, last=target)
                    log(f"已从板子拷贝录制 {session['name']}" + (f" → {target}" if target != session["name"] else ""))
                    self.sources._synced(self.root / target)

    def _target(self, session, board):
        """The folder name for this session here, or None if it is here already."""
        name, k = session["name"], 1
        while True:
            candidate = name if k == 1 else (f"{name}_{board}" if k == 2 else f"{name}_{board}_{k - 1}")
            meta_path = self.root / candidate / "session.json"
            if not (self.root / candidate).exists():
                return candidate
            try:
                meta = json.loads(meta_path.read_text())
            except (OSError, ValueError):
                meta = {}
            if (
                meta.get("started_unix_ns") == session.get("started_unix_ns")
                and (meta.get("board") or {}).get("id") == board
            ):
                return None
            k += 1

    def _fetch(self, sock, session, target):
        total = sum(f["size"] for f in session["files"])
        free = shutil.disk_usage(self.root).free
        if free < total + (1 << 30):
            raise OSError(
                f"笔记本空间不足：录制 {session['name']} 有 {total / 1e9:.1f} GB，"
                f"连同 1 GB 余量要 {(total + (1 << 30)) / 1e9:.1f} GB，{self.root} 所在的盘只剩 {free / 1e9:.1f} GB"
            )
        if not any(f["name"] == "session.json" for f in session["files"]):
            raise ValueError(f"板子上的录制 {session['name']} 缺少 session.json")
        staging = self.root / ".incoming" / target
        shutil.rmtree(staging, ignore_errors=True)
        staging.mkdir(parents=True)
        self.state.update(current=target, done=0, total=total)
        try:
            for file in session["files"]:
                self._send(sock, {"type": "get", "session": session["name"], "file": file["name"]})
                header, _ = self._reply(sock, "file")
                size, digest, received = int(header["size"]), hashlib.sha256(), 0
                with open(staging / file["name"], "wb") as out:
                    while received < size:
                        _, chunk = self._reply(sock, "chunk")
                        out.write(chunk)
                        digest.update(chunk)
                        received += len(chunk)
                        self.state["done"] += len(chunk)
                    out.flush()
                    os.fsync(out.fileno())
                end, _ = self._reply(sock, "file_end")
                if received != size or end.get("sha256") != digest.hexdigest():
                    raise ValueError(f"{session['name']}/{file['name']} 校验不一致，重新拷贝")
            os.replace(staging, self.root / target)
        finally:
            shutil.rmtree(staging, ignore_errors=True)


class RemotePort:
    """capture.serial_ports entry for an encoder on the board: send_serial()
    writes through it as it would to a local pyserial port."""

    def __init__(self, link, index):
        self.link, self.index = link, index

    def write(self, data):
        line = bytes(data).decode().rstrip("\r\n")
        reply = self.link.request({"type": "serial_write", "index": self.index, "line": line}, timeout=3)
        if reply.get("error"):
            raise ValueError(reply["error"])


def board_identity(available):
    """validate_bindings() identity for devices on the board: the node a
    stable path stands for in the board's own scan."""

    def identity(device, kind):
        for row in available.get(kind, []):
            if device in (row["device"], row["node"]):
                return row["node"]
        return device

    return identity


class EdgeSources:
    """capture.sources in edge mode. Same interface as sources.SourceManager
    (start / apply / close / scan), plus status() for the page, the board's
    recordings (start_recording / stop_recording) and on_synced, which app.py
    sets to process each session copied from the board."""

    def __init__(self, capture, host, port, sync_port):
        self.capture = capture
        self.address = f"{host}:{port}"
        self.board_id = None
        self.record = {}  # the board's last record_state
        self.on_synced = None
        self.synced_waiting = []  # copied before app.py set on_synced
        self.clock = ClockMap()
        self.config_lock = threading.Lock()
        self.sent_config = None
        self.started = False
        self.stop = threading.Event()
        self.message = "正在连接板子…"
        self.board_host = None
        self.stats = None
        self.dropped_seen = self.dropped_base = None
        self.latency = deque(maxlen=600)  # (arrival, ms) per image: arrival - mapped board time
        self.sent_rate = None  # bytes/s of samples the board got onto the link (from its stats)
        self.stats_last = None  # (board t, received, sent, dropped, writes) from the previous stats
        self.rates = {}  # per second between the last two stats (see _stats)
        self.insight = None  # the board's last Insight9 status, with "arrival"
        self.graph = None
        # Head state, as sources.py keeps it per ROS node.
        self.last_vio = None
        self.last_info = None
        self.stereo_infos = {}
        self.pending = {"left": None, "right": None}
        self.gravity = None
        self.gravity_samples = 0
        self.transforms = {}  # (target frame, source frame) -> 4x4
        self.link = EdgeLink(host, port, self._message, self._link_changed)
        self.sync = EdgeSync(self, host, sync_port)
        self.watcher = threading.Thread(target=self._watch, name="edge-plan", daemon=True)

    # ---- SourceManager interface
    def start(self):
        if self.started:
            return
        self.started = True
        self._install_ports()
        self.capture.source_state("edge", "connecting", f"正在连接板子 {self.address}")
        self.link.start()
        self.sync.start()
        self.watcher.start()

    def close(self):
        if self.stop.is_set():
            return
        self.stop.set()
        self.sync.close()
        # Nothing more to stream: the board drops the topics only this host
        # wanted and goes on as it would on its own (a recording continues).
        self.link.send({"type": "config", "config": {"head": {}, "rgb": [], "serial": []}})
        self.link.close()
        if self.watcher.is_alive():
            self.watcher.join(2)

    def scan(self):
        return self.link.request({"type": "scan"}, timeout=5)["result"]

    INSIGHT_ACTIONS = ("refresh", "wake", "sleep", "restart", "reboot")

    def insight_action(self, action):
        """A button on the page's Insight9 panel, carried out by the board
        (only it reaches Insight9's own HTTP API); returns its message."""
        if action not in self.INSIGHT_ACTIONS:
            raise ValueError(f"未知的 Insight9 操作：{action}")
        # Restarting its camera program takes a few seconds on the board.
        reply = self.link.request({"type": "insight_action", "action": action}, timeout=30)
        if reply.get("error"):
            raise ValueError(reply["error"])
        return reply.get("message") or "完成"

    def apply(self, value):
        """The page's device bindings, checked against the board's scan, kept
        in _devices.json and the capture.json template like SourceManager.apply,
        then sent to the board, which restarts only the devices that changed."""
        capture = self.capture
        if self.recording():
            raise ValueError("板子正在录制，请先停止录制，再选择设备")
        with capture.lock:
            if capture.active or capture.draining or capture.reconfiguring:
                raise ValueError("请先停止录制，再选择设备")
            capture.reconfiguring = True
        old = copy.deepcopy({key: capture.config.get(key, []) for key in ("rgb", "serial")})
        try:
            available = self.scan()
            settings = validate_bindings(value, old, available, board_identity(available))
            capture.queue.join()
            with capture.lock:
                capture.config.update(settings)
                for key in list(capture.source_states):
                    if key not in HEAD_STATES:
                        capture.source_states.pop(key, None)
                capture.grippers.clear()
                for key in list(capture.latest):
                    if key not in ("image/head", "vio/head", "stereo/head"):
                        capture.latest.pop(key, None)
                        capture.arrivals.pop(key, None)
                for key in list(capture.preview):
                    if key != "head":
                        capture.preview.pop(key, None)
            self._install_ports()
            self._send_config(force=True)
            # With fps, VIO and tracking too, so a device change keeps them.
            capture.save_devices()
            _sync_device_template(capture, settings)
            return settings
        finally:
            with capture.lock:
                capture.reconfiguring = False

    def status(self):
        """For the page (app.py adds it to /api/status as "edge")."""
        now = time.monotonic()
        stats = self.stats if self.link.connected else None
        dropped = None
        if stats and self.dropped_base is not None:
            dropped = sum((stats.get("dropped") or {}).values()) - sum(self.dropped_base.values())
        rates = self.rates if stats else {}
        head_topic = (self.capture.config.get("head") or {}).get("image_topic")
        return {
            "address": self.address,
            "connected": self.link.connected,
            "message": self.message,
            "host": self.board_host,
            "latency_ms": spread([ms for t, ms in list(self.latency) if now - t < 2]),
            "clock_offset_s": None if self.clock.offset is None else round(self.clock.offset, 4),
            "cpu_percent": stats and stats.get("cpu_percent"),
            "temperature_c": stats and stats.get("temperature_c"),
            "queue_mb": stats and stats.get("queue_mb"),
            "dropped": dropped,
            # Samples per second the board got onto the link, and the cable's
            # negotiated speed / duplex on the board's side.
            "sent_mb_s": None if stats is None or self.sent_rate is None else round(self.sent_rate / 1e6, 1),
            "link": stats and stats.get("link"),
            # What the board itself gets per source (what it records), what it
            # sends on, and how: messages and writes per second, drops per second.
            **rates,
            "head_hz": rates["board_hz"].get("ros:%s" % head_topic, 0.0) if "board_hz" in rates else None,
            "insight": self.insight if self.link.connected and self.insight
            and now - self.insight["arrival"] < 20 else None,
            "board_id": self.board_id,
            "record": self.record if self.link.connected else {},
            "sync": self.sync.status(),
        }

    # ---- the board's recordings
    def recording(self):
        """Name of the board's recording in progress, if connected and recording."""
        return self.record.get("recording") if self.link.connected else None

    def start_recording(self, label):
        reply = self.link.request({"type": "record_start", "label": label or ""}, timeout=10)
        if reply.get("error"):
            raise ValueError(reply["error"])
        capture = self.capture
        # The live trajectory restarts with the recording, as in local mode.
        with capture.lock:
            capture.observation = {}
            capture.history.clear()
            capture.history_epoch += 1
            capture.pose.reset_reference()
            capture.table_in_use = None  # the writer puts a calibrated table frame back
        return reply["name"]

    def stop_recording(self):
        """Stops the board's recording (it closes the session on its card);
        the copy to this host starts right after."""
        reply = self.link.request({"type": "record_stop"}, timeout=150)
        if reply.get("error"):
            raise ValueError(reply["error"])
        self.sync.trigger()
        return reply.get("name")

    def set_on_synced(self, callback):
        self.on_synced = callback
        waiting, self.synced_waiting = self.synced_waiting, []
        for path in waiting:
            callback(path)

    def _synced(self, path):
        if self.on_synced is None:
            self.synced_waiting.append(path)
        else:
            self.on_synced(path)

    def _board(self, h):
        """Sent by the board right after connecting: its id and the device
        bindings it records with. Those are the board's (its cameras and
        encoders); they replace this host's for as long as it is connected.
        Then this host's configuration goes back, and the board keeps it."""
        capture = self.capture
        self.board_id = h.get("board_id")
        bindings = h.get("bindings")
        if bindings is not None:
            bindings = {"rgb": bindings.get("rgb", []), "serial": bindings.get("serial", [])}
            if bindings != {key: capture.config.get(key, []) for key in ("rgb", "serial")}:
                with capture.lock:
                    capture.config.update(copy.deepcopy(bindings))
                    for key in list(capture.source_states):
                        if key not in HEAD_STATES:
                            capture.source_states.pop(key, None)
                    capture.grippers.clear()
                    for key in list(capture.latest):
                        if key not in ("image/head", "vio/head", "stereo/head"):
                            capture.latest.pop(key, None)
                            capture.arrivals.pop(key, None)
                    for key in list(capture.preview):
                        if key != "head":
                            capture.preview.pop(key, None)
                self._install_ports()
                log(f"使用板子 {self.board_id} 上保存的设备绑定")
        self._send_config(force=True)
        self.sync.trigger()

    def _record_state(self, h):
        was = self.record.get("recording")
        before = self.record.get("unsynced", 0)
        self.record = {k: v for k, v in h.items() if k != "type"}
        if (was and not self.record.get("recording")) or self.record.get("unsynced", 0) > before:
            self.sync.trigger()  # a recording ended, here or on the board

    # ---- what the board should collect
    def _imu_topic(self):
        head = self.capture.config["head"]
        return head.get("imu_topic", head["vio_topic"].rsplit("/", 1)[0] + "/imu")

    def _imu_wanted(self):
        """As sources.py: the IMU only gives the gravity direction, which
        capture.start() needs when VIO is off; with VIO on it is still taken
        for its first 300 samples, so a gravity estimate exists either way."""
        return not self.capture.config.get("vio_enabled", True) or self.gravity_samples < 300

    def _plan(self):
        capture = self.capture
        config, head = capture.config, capture.config["head"]
        wanted = {
            key: head[key]
            for key in ("image_topic", "info_topic", "vio_topic", "imu_frame", "physical_imu_frame", "rgb_frame", "left_frame")
            if head.get(key)
        }
        if self._imu_wanted():
            wanted["imu_topic"] = self._imu_topic()
        if capture.tracking == "stereo" and not capture.stereo_missing():
            # The infrared pair is ~14 MB/s: only with stereo tracking.
            for key in ("left_topic", "right_topic", "left_info_topic", "right_info_topic"):
                wanted[key] = head[key]
        return {
            "ros_domain_id": int(config.get("ros_domain_id", 0)),
            "head": wanted,
            "rgb": copy.deepcopy(config.get("rgb", [])),
            "serial": copy.deepcopy(config.get("serial", [])),
            # What the board records with from now on (and keeps for when it
            # records on its own): this host's whole configuration.
            "capture_config": copy.deepcopy(config),
        }

    def _send_config(self, force=False):
        with self.config_lock:
            plan = self._plan()
            if not force and plan == self.sent_config:
                return
            if self.link.send({"type": "config", "config": plan}):
                self.sent_config = plan

    def _install_ports(self):
        capture = self.capture
        with capture.serial_lock:
            capture.serial_ports.clear()
            for index, item in enumerate(capture.config.get("serial", [])):
                if item.get("device"):
                    capture.serial_ports[index] = RemotePort(self.link, index)

    def _head_stale(self):
        return time.monotonic() - self.capture.latest.get("image/head", 0) > 2

    def _check_topics(self):
        """While no head frame arrives, say which configured topic the board
        cannot see (wrong name, ROS_DOMAIN_ID, or Insight9 not on its USB)."""
        graph, capture = self.graph, self.capture
        if not graph or not self.link.connected or not self._head_stale():
            return
        head = capture.config["head"]
        keys = ["image_topic", "info_topic"] + (["vio_topic"] if capture.config.get("vio_enabled", True) else [])
        present = {name for name, *_ in graph.get("topics", [])}
        missing = [head[key] for key in keys if head.get(key) and head[key] not in present]
        if missing:
            capture.source_state(
                "image/head",
                "connecting",
                f"板子上没有话题 {', '.join(missing)}（ROS_DOMAIN_ID={graph.get('domain')}）："
                "检查 Insight9 的 USB 线和供电，或 capture.json 的 head 话题名",
            )

    def _watch(self):
        while not self.stop.wait(0.5):
            try:
                if self.capture.tracking != "stereo":
                    self.pending = {"left": None, "right": None}
                if self.sent_config is not None:  # configured since connecting
                    self._send_config()
                self._check_topics()
            except Exception as exc:
                log("配置同步出错：", repr(exc))

    # ---- link events
    def _link_changed(self, connected, message):
        capture = self.capture
        if connected:
            self.clock.reset()
            self.dropped_seen = self.dropped_base = None
            self.stats_last = self.sent_rate = self.insight = None
            self.rates = {}
            self.last_info = None
            self.stereo_infos.clear()
            self.pending = {"left": None, "right": None}
            self.message = ""
            self.board_id, self.record = None, {}
            capture.source_state("edge", "ready", "")
            with self.config_lock:
                self.sent_config = None
            # The configuration goes out once the board has said which device
            # bindings it keeps ("board"), or right after "hello" from an older
            # agent that never will.
        else:
            self.message = message
            self.stats = None
            capture.source_state("edge", "disconnected", message)

    def _message(self, header, payload, arrival):
        kind = header.get("type")
        if kind == "hb":
            self.clock.observe(header["t"], arrival)
            return
        board_t = header.get("t")
        received = arrival if board_t is None else self.clock.local(board_t, arrival)
        if kind == "ros":
            self._ros(header, payload, received, arrival)
        elif kind == "jpeg":
            self._jpeg(header, payload, received, arrival)
        elif kind == "serial":
            self._serial(header, payload, received)
        elif kind == "tf":
            self._tf(header)
        elif kind == "state":
            self._state(header)
        elif kind == "stats":
            self._stats(header)
        elif kind == "graph":
            self.graph = header
        elif kind == "insight":
            self.insight = {**header, "arrival": arrival}
        elif kind == "record_state":
            self._record_state(header)
        elif kind == "board":
            self._board(header)
        elif kind == "hello":
            self.clock.observe(header["t"], arrival)
            self.board_host = header.get("host")
            if int(header.get("version", 0)) < PROTOCOL:
                self.message = "板子上的 edge_agent 版本过旧（不能在板子上录制），请重新运行 deploy/rdk_x5/deploy_edge.sh"
                self.capture.source_state("edge", "invalid", self.message)
                self._send_config(force=True)

    # ---- samples, handled as sources.py handles the local ones
    def _ros(self, h, payload, received, arrival):
        role = h.get("role", "")
        stamp = int(h.get("stamp_ns", 0))
        if role == "vio_topic":
            self._vio(h, stamp, received)
        elif role == "info_topic":
            self._info(h)
        elif role == "image_topic":
            self.latency.append((arrival, (arrival - received) * 1000))
            self._head_image(h, payload, stamp, received)
        elif role == "imu_topic":
            self._imu(h)
        elif role in ("left_info_topic", "right_info_topic"):
            self._stereo_info(role.split("_", 1)[0], h)
        elif role in ("left_topic", "right_topic"):
            self._stereo_image(role.split("_", 1)[0], h, payload, stamp, received)
        elif role.startswith("rgb:"):
            self._rgb_topic(role[4:], h, payload, stamp, received)

    def _vio(self, h, stamp, received):
        capture = self.capture
        position, quaternion = list(h.get("p") or ()), list(h.get("q") or ())
        if (
            len(position) != 3
            or len(quaternion) != 4
            or not np.isfinite(np.array(position + quaternion, float)).all()
            or np.linalg.norm(quaternion) < 1e-8
        ):
            capture.source_state("vio/head", "invalid", "无效 VIO 数值")
            return
        # More than 2 s without VIO (on the board's clock): a new trajectory
        # reference generation, as sources.py does.
        if self.last_vio is not None and received - self.last_vio > 2:
            capture.pose.generation += 1
            capture.pose.buffer.clear()
            capture.pose.previous.clear()
        self.last_vio = received
        capture.pose.add_vio(PoseSample(stamp, np.array(position), np.array(quaternion)))
        capture.submit("vio", "head", stamp, {
            "position": position, "quaternion_xyzw": quaternion,
            "frame_id": h.get("frame_id", ""), "pose_frame": capture.config["head"]["imu_frame"],
        }, received)
        capture.vio_added()  # wakes frames waiting for this sample

    def _info(self, h):
        capture, head = self.capture, self.capture.config["head"]
        body = (h.get("width"), h.get("height"), tuple(h.get("p") or ()), tuple(h.get("k") or ()),
                tuple(h.get("d") or ()), h.get("frame_id"))
        if body == self.last_info:
            return  # repeated every second by the board: nothing changed
        self.last_info = body
        rectified = head.get("rectified", True)
        try:
            intrinsic = (
                np.array(h["p"], float).reshape(3, 4)[:, :3]
                if rectified
                else np.array(h["k"], float).reshape(3, 3)
            )
        except (KeyError, TypeError, ValueError):
            return
        if not rectified and np.any(np.abs(np.asarray(h.get("d") or [], float)) > 1e-8):
            capture.source_state("calibration", "invalid", "头部输入须为已校正图像；请使用 image_rect_raw")
            return
        if intrinsic[0, 0] > 0 and intrinsic[1, 1] > 0 and np.isfinite(intrinsic).all():
            capture.source_state("calibration", "ready")
            capture.intrinsic = intrinsic
            capture.calibration = {
                "intrinsic": intrinsic.tolist(),
                "width": h.get("width"),
                "height": h.get("height"),
                "frame_id": h.get("frame_id", ""),
            }

    def _head_image(self, h, payload, stamp, received):
        if h.get("msg") == "CompressedImage":
            self.capture.submit("image", "head", stamp, bytes(payload), received)
        elif h.get("msg") == "Image":
            # Converted, rotated and encoded on Capture's head pool.
            image = RawImage(h["encoding"], h["height"], h["width"], h["step"], np.frombuffer(payload, np.uint8))
            self.capture.submit("image", "head", stamp, image, received)

    def _imu(self, h):
        capture, head = self.capture, self.capture.config["head"]
        accel = np.asarray(h.get("a") or (), float)
        # At rest the accelerometer reads +1 g pointing up; skip samples
        # dominated by motion.
        if accel.shape != (3,) or not np.isfinite(accel).all() or abs(np.linalg.norm(accel) - 9.81) > 1.5:
            return
        frame = h.get("frame_id", "")
        if frame not in ("", head["imu_frame"]):
            transform = self.transforms.get((head["imu_frame"], frame))
            if transform is None:
                return  # the board sends this TF within a second
            accel = transform[:3, :3] @ accel
        self.gravity = accel if self.gravity is None else 0.98 * self.gravity + 0.02 * accel
        self.gravity_samples += 1
        capture.pose.gravity_up = self.gravity / np.linalg.norm(self.gravity)

    def _stereo_info(self, side, h):
        value = (list(h.get("p") or ()), h.get("width"), h.get("height"))
        if len(value[0]) != 12 or self.stereo_infos.get(side) == value:
            return
        self.stereo_infos[side] = value
        if len(self.stereo_infos) == 2:
            (left_p, width, height), (right_p, _, _) = self.stereo_infos["left"], self.stereo_infos["right"]
            self.capture.stereo = stereo_pose.calibration(left_p, right_p, width, height)

    def _stereo_image(self, side, h, payload, stamp, received):
        """Pair left / right by stamp (one exposure, within 2 ms) and submit
        each pair once, as sources.py does."""
        capture = self.capture
        if capture.tracking != "stereo":
            return  # switched back to RGB; the board drops the pair within a second
        if h.get("encoding") not in ("mono8", "8UC1"):
            capture.source_state("stereo/head", "invalid", f"红外图须为 mono8，收到 {h.get('encoding')}")
            return
        try:
            height, width, step = int(h["height"]), int(h["width"]), int(h["step"])
            image = np.frombuffer(payload, np.uint8, count=height * step).reshape(height, step)[:, :width].copy()
        except (KeyError, TypeError, ValueError):
            capture.source_state("stereo/head", "invalid", "红外图尺寸与数据长度不符")
            return
        other = "right" if side == "left" else "left"
        current = (stamp, image)
        self.pending[side] = current
        mate = self.pending[other]
        if mate is not None and abs(mate[0] - current[0]) <= 2_000_000:
            left, right = (current, mate) if side == "left" else (mate, current)
            self.pending = {"left": None, "right": None}
            capture.submit("stereo", "head", left[0], (left[1], right[1]), received)

    def _rgb_topic(self, name, h, payload, stamp, received):
        """An rgb item bound to a ROS topic (on the board's ROS graph)."""
        if h.get("msg") == "CompressedImage":
            self.capture.submit("image", name, stamp, bytes(payload), received)
            return
        try:
            bgr, _ = raw_bgr_gray(
                RawImage(h["encoding"], h["height"], h["width"], h["step"], np.frombuffer(payload, np.uint8)), False
            )
            ok, jpeg = cv2.imencode(".jpg", bgr)
        except (KeyError, ValueError, cv2.error) as exc:
            self.capture.source_state("image/" + name, "invalid", f"无法转换 ROS 图像：{exc}")
            return
        if ok:
            self.capture.submit("image", name, stamp, jpeg.tobytes(), received)

    def _jpeg(self, h, payload, received, arrival):
        name = h.get("name")
        if not any(item.get("name") == name for item in self.capture.config.get("rgb", [])):
            return  # e.g. still in flight from a binding just removed
        self.latency.append((arrival, (arrival - received) * 1000))
        # Like a local camera: the (mapped) kernel capture time is both the
        # stamp and the sample time.
        self.capture.submit("image", name, int(received * 1e9), bytes(payload), received)

    def _serial(self, h, payload, received):
        index = int(h.get("index", -1))
        items = self.capture.config.get("serial", [])
        if 0 <= index < len(items):
            item = items[index]
            handle_serial_line(self.capture, item, index, bytes(payload), item.get("device"), received=received)

    def _tf(self, h):
        capture, head = self.capture, self.capture.config["head"]
        try:
            matrix = matrix_from_transform(list(h["translation"]), list(h["rotation"]))
        except (KeyError, TypeError, ValueError):
            return
        key = (h.get("target"), h.get("source"))
        self.transforms[key] = matrix
        if key == (head.get("imu_frame"), head.get("physical_imu_frame")):
            capture.pose_from_imu = matrix
        elif head.get("physical_imu_frame") == head.get("imu_frame"):
            capture.pose_from_imu = np.eye(4)
        if key == (head.get("imu_frame"), head.get("rgb_frame")):
            capture.imu_from_rgb = matrix
        if head.get("left_frame") and key == (head.get("imu_frame"), head["left_frame"]):
            # Stereo tracking's IMU -> left infrared camera; kept in either mode
            # so a switch to stereo finds it ready.
            capture.imu_from_left = matrix

    def _state(self, h):
        """The board's device states, shown on the page like local ones."""
        capture, key = self.capture, h.get("key", "")
        state, message, device = h.get("state"), h.get("message") or "", h.get("device")
        if key.startswith("image/"):
            if any(item.get("name") == key[6:] for item in capture.config.get("rgb", [])):
                capture.source_state(key, state, message, device)
        elif key.startswith("serial/"):
            try:
                index = int(key[7:])
            except ValueError:
                return
            if index < len(capture.config.get("serial", [])):
                capture.source_state(key, state, message, device)
        elif key == "ros" and state in ("connecting", "disconnected") and self._head_stale():
            capture.source_state("image/head", state, "板子：" + message)

    def _stats(self, h):
        """Board stats for the page; images the board had to drop (link too
        slow) are added to the recording's queue_drops while recording.

        Rates come from the counters' change since the previous stats (about
        a second earlier): image/rgb_left_up received 3012 -> 3042 frames in
        1.0 s is 30 Hz on the board; ros:/c1/camera/vio_100hz sent 900 -> 1000
        is 100 Hz on the link. Bytes sent the same way give the link's MB/s."""
        self.stats = h
        dropped = dict(h.get("dropped") or {})
        snapshot = (
            float(h.get("t") or 0),
            _counters(h.get("received")),
            _counters(h.get("sent")),
            sum(int(v) for v in dropped.values()),
            int(h.get("writes") or 0),
        )
        last, self.stats_last = self.stats_last, snapshot
        if last is not None and snapshot[0] > last[0]:
            dt = snapshot[0] - last[0]
            board, sent = _per_second(snapshot[1], last[1], dt), _per_second(snapshot[2], last[2], dt)
            rate = sum(b for _, b in sent.values())
            self.sent_rate = rate if self.sent_rate is None else 0.5 * self.sent_rate + 0.5 * rate
            self.rates = {
                "board_hz": {k: round(n, 1) for k, (n, _) in sorted(board.items())},
                "board_mb_s": round(sum(b for _, b in board.values()) / 1e6, 1),
                "sent_hz": {k: round(n, 1) for k, (n, _) in sorted(sent.items())},
                "msgs_s": round(sum(n for n, _ in sent.values())),
                "writes_s": round(max(0, snapshot[4] - last[4]) / dt),
                "dropped_s": round(max(0, snapshot[3] - last[3]) / dt, 1),
            }
        seen, self.dropped_seen = self.dropped_seen, dropped
        if seen is None:  # first stats since connecting: the board counts since it started
            self.dropped_base = dropped
            return
        capture = self.capture
        if capture.active:
            for key, count in dropped.items():
                delta = count - seen.get(key, 0)
                if delta > 0:
                    name = "edge:" + key
                    capture.drops[name] = capture.drops.get(name, 0) + delta


def _counters(value):
    """The board's {key: [messages, bytes]} as {key: (messages, bytes)}."""
    out = {}
    for key, v in (value or {}).items():
        if isinstance(v, (list, tuple)) and len(v) == 2:
            out[key] = (int(v[0]), int(v[1]))
    return out


def _per_second(now, then, dt):
    """{key: (messages/s, bytes/s)} between two _counters dt seconds apart; a
    key new since then counts from zero."""
    rates = {}
    for key, (n, b) in now.items():
        n0, b0 = then.get(key, (0, 0))
        if n >= n0 and b >= b0:
            rates[key] = ((n - n0) / dt, (b - b0) / dt)
    return rates


def start_edge_layer(capture):
    """app.py's entry with "edge" in capture.json: capture.sources becomes the
    board. Returns it (close() ends the live link; the board carries on)."""
    edge = capture.config["edge"]
    port = int(edge.get("port", 8765))
    sources = EdgeSources(capture, edge.get("host", "192.168.127.10"), port, int(edge.get("sync_port", port + 1)))
    capture.sources = sources
    sources.start()
    return sources
