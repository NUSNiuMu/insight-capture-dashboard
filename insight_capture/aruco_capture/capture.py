"""Bounded input queue and one SQLite recording writer.

Head frames are heavy (JPEG decode, 90° rotation, re-encode, ArUco detection:
~70 ms on an Orin NX) while everything else only needs an INSERT. The stateless
part of each head frame therefore starts on a thread pool the moment it is
submitted, and the queue carries a future in its place; the single writer thread
keeps every stateful step (pose filter, reference, SQLite) in arrival order and
just collects the result. OpenCV releases the GIL, so the pool runs in parallel.
"""

import json
import queue
import re
import sqlite3
import threading
import time
from collections import defaultdict, deque
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from .pose import GRAVITY_FRAME, DirectPose, camera_view, marker_detector


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)
    )
    temporary.replace(path)


class Capture:
    def __init__(self, config_path, output):
        self.root = Path(output).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.config_path = Path(config_path)
        self.config = json.loads(self.config_path.read_text())
        self.default_rgb = self.config.get("rgb", [])
        override = self.root / "_devices.json"
        if override.is_file():
            self.config.update(
                {
                    key: value
                    for key, value in json.loads(override.read_text()).items()
                    if key in ("rgb", "serial", "fps", "vio_enabled", "capture_mode", "record_name")
                }
            )
        names = ["head"] + [x["name"] for x in self.config.get("rgb", [])]
        if len(names) != len(set(names)) or any(
            not re.fullmatch(r"[A-Za-z0-9_]+", name) for name in names
        ):
            raise ValueError("相机名称须唯一，且仅含字母、数字和下划线")
        if (
            set(self.config["arms"]) != {"left", "right"}
            or len(set(self.config["arms"].values())) != 2
        ):
            raise ValueError("左右手须分别绑定两个不同的 cube")
        if (
            not 1 <= self.config.get("fps", 20) <= 120
            or not 0 < self.config.get("sync_tolerance_ms", 40) <= 100
        ):
            raise ValueError("fps 或同步容差超出范围")
        if self.config.get("capture_mode", "umi") not in ("umi", "teleop"):
            self.config["capture_mode"] = "umi"
        self.pose = DirectPose(self.config)
        # teleop.Link, attached by the app: robot state in 遥操作 mode.
        self.teleop = None
        self.lock = threading.RLock()
        # ~370 samples/s with four 60 fps USB cameras: 512 rides out the
        # writer briefly waiting on a head frame without dropping samples.
        self.queue = queue.Queue(maxsize=512)
        self.stop_event = threading.Event()
        self.stop_lock = threading.Lock()
        self.draining = False
        self.active = None
        self.db = None
        self.error = None
        self.reconfiguring = False
        self.sources = None
        self.source_states = {}
        self.drops = {}
        self.latest = {}
        self.arrivals = defaultdict(lambda: deque(maxlen=500))
        self.grippers = {}
        self.serial_ports = {}
        self.serial_lock = threading.Lock()
        self.serial_log = defaultdict(lambda: deque(maxlen=200))
        self.serial_log_seq = 0
        self.serial_angle = {}
        self.history = deque(maxlen=2400)
        self.history_sequence = 0
        self.history_epoch = 0
        self.history_generation = self.pose.generation
        self.history_time = 0.0
        self.preview = {}
        self.observation = {}
        self.intrinsic = None
        self.imu_from_rgb = None
        self.calibration = {}
        self.started = 0.0
        self.session_generation = 0
        self.last_commit = 0.0
        self.reference_pending = False
        # Four workers keep up with a 30 fps head stream at ~70 ms per frame.
        self.head_pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="head")
        self.head_local = threading.local()
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()

    def submit(self, kind, name, stamp_ns, value, received=None):
        now = time.monotonic() if received is None else received
        if self.draining or self.reconfiguring or self.stop_event.is_set():
            return
        key = ("image" if kind == "raw_image" else kind) + "/" + name
        self.latest[key] = now
        self.arrivals[key].append(now)
        if kind in ("image", "raw_image", "vio"):
            self.source_states[key] = {
                "state": "ready",
                "message": "",
                "device": self.source_states.get(key, {}).get("device"),
            }
        if kind == "image" and name != "head":
            # USB camera JPEGs are previewed as they arrive. They need no
            # processing, and routing them through the queue made the live view
            # trail by however long the queue was backed up behind head frames.
            self.preview[name] = value
        if kind == "image" and name == "head":
            value = self.head_pool.submit(self._prepare_head, int(stamp_ns), value)
        try:
            session = self.active if now >= self.started else None
            self.queue.put_nowait((session, kind, name, now, int(stamp_ns), value))
        except queue.Full:
            if isinstance(value, Future):
                value.cancel()
            key = kind + "/" + name
            self.drops[key] = self.drops.get(key, 0) + 1

    def _prepare_head(self, stamp, value):
        """Everything about one head frame that does not depend on earlier frames."""
        head = None
        if self.config.get("vio_enabled", True):
            # The VIO sample bracketing this frame may still be in flight.
            deadline = time.monotonic() + 0.05
            head = self.pose.buffer.lookup(stamp)
            while head is None and time.monotonic() < deadline:
                time.sleep(0.002)
                head = self.pose.buffer.lookup(stamp)
        # Insight9 is mounted rotated; rotate only the copy that gets
        # recorded/previewed/exported. ArUco detection keeps the un-rotated
        # decode, so the intrinsics/extrinsic calibration (tied to the camera's
        # physical, un-rotated frame) stays valid.
        display, detections = value, None
        bgr = cv2.imdecode(np.frombuffer(value, np.uint8), cv2.IMREAD_COLOR)
        if bgr is not None:
            ok, jpeg = cv2.imencode(".jpg", cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE))
            if ok:
                display = jpeg.tobytes()
        if bgr is not None and not self.teleop_mode():
            # Teleop poses come from the robot: no cubes to look for.
            detections = self._head_detector().detectMarkers(
                cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            )
        return head, display, detections

    def _head_detector(self):
        """A per-thread ArUco detector, rebuilt when the refinement setting changes."""
        key = (id(self.pose), self.pose.refinement)
        local = self.head_local
        if getattr(local, "key", None) != key:
            local.detector = marker_detector(
                self.pose._detector.getDictionary(), self.pose.refinement
            )
            local.key = key
        return local.detector

    def source_state(self, key, state, message="", device=None):
        old = self.source_states.get(key, {})
        if old == {
            "state": state,
            "message": message,
            "device": device or old.get("device"),
        }:
            return
        with self.lock:
            old = self.source_states.get(key, {})
            if state != "ready":
                self.latest.pop(key, None)
                if key.startswith("image/"):
                    self.preview.pop(key.split("/", 1)[1], None)
                elif key.startswith("serial/"):
                    index = int(key.split("/")[1])
                    items = self.config.get("serial", [])
                    hands = (
                        items[index].get("hands", "both")
                        if index < len(items)
                        else "both"
                    )
                    for side in ("left", "right"):
                        if hands in (side, "both"):
                            self.grippers.pop(side, None)
                            self.latest.pop("gripper/" + side, None)
                elif key == "calibration":
                    self.intrinsic = None
            self.source_states[key] = {
                "state": state,
                "message": message,
                "device": device or old.get("device"),
            }

    def log_serial(self, index, payload):
        with self.lock:
            self.serial_log_seq += 1
            self.serial_log[index].append({"seq": self.serial_log_seq, **payload})

    def send_serial(self, index, line):
        with self.serial_lock:
            port = self.serial_ports.get(index)
            if port is None:
                raise ValueError("串口未连接，无法发送命令")
            port.write((line + "\n").encode())

    def teleop_mode(self):
        return self.config.get("capture_mode") == "teleop"

    def start(self, label=None):
        with self.lock:
            if self.active or self.draining or self.reconfiguring:
                raise ValueError("已经在录制或正在停止")
            teleop = self.teleop_mode()
            if teleop:
                # Poses come from the robot: no intrinsics, extrinsic or VIO needed.
                if time.monotonic() - self.latest.get("image/head", 0) > 2:
                    raise ValueError("等待 Insight9 RGB")
                if self.teleop is None or not self.teleop.fresh():
                    if self.teleop is None:
                        raise ValueError("遥操作接口未启动")
                    direct = self.teleop.reader
                    raise ValueError(
                        f"没有收到机械臂状态：直读控制器 {direct.config['robot_ip']} "
                        f"{'（' + direct.error + '）' if direct.error else '无数据'}，"
                        f"遥操作状态流 UDP {self.teleop.config['port']} 也没有数据"
                    )
            else:
                if (
                    time.monotonic() - self.latest.get("image/head", 0) > 2
                    or self.intrinsic is None
                    or self.imu_from_rgb is None
                ):
                    raise ValueError("等待 Insight9 RGB、CameraInfo 和 IMU→RGB 外参")
                if self.config.get("vio_enabled", True) and (
                    self.pose.last_vio is None
                    or time.monotonic() - self.latest.get("vio/head", 0) > 2
                ):
                    raise ValueError("等待 Insight9 VIO")
                if not self.config.get("vio_enabled", True) and self.pose.gravity_up is None:
                    raise ValueError("等待 Insight9 IMU 重力方向")
            label = (label or "").strip() or ("Teleop" if teleop else "My_Capture")
            if not re.fullmatch(r"[A-Za-z0-9_-]+", label):
                raise ValueError("录制名称只能包含字母、数字、下划线和短横线")
            stamp = time.strftime("%Y%m%d_%H%M%S")
            name = f"{label}_{stamp}"
            suffix = 2
            while (self.root / name).exists():
                name = f"{label}_{stamp}_{suffix}"
                suffix += 1
            directory = self.root / name
            directory.mkdir()
            self.started = time.monotonic()
            self.session_generation = self.pose.generation
            # The teleop frame W is fixed: no reference pose to wait for.
            self.reference_pending = not teleop
            self.history.clear()
            self.history_epoch += 1
            self.error = None
            self.drops = {}
            try:
                self.db = sqlite3.connect(
                    directory / "capture.sqlite3", check_same_thread=False
                )
                self.db.execute("PRAGMA journal_mode=WAL")
                self.db.execute(
                    "CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)"
                )
                self.db.execute("CREATE INDEX sample_time ON samples(kind,name,t)")
                write_json(
                    directory / "session.json",
                    {
                        "config": self.config,
                        "started_unix_ns": time.time_ns(),
                        "clock": "host_monotonic; USB RGB at V4L2 capture, other sources at receive",
                        "status": "recording",
                        "calibration": self.calibration,
                        "capture_mode": "teleop" if teleop else "umi",
                        **({"teleop": self.teleop.config, "reference_frame": self.teleop.config["frame"]}
                           if teleop else {}),
                    },
                )
                write_json(directory / "segments.json", [])
            except Exception:
                if self.db is not None:
                    self.db.close()
                    self.db = None
                raise
            self.active = name
            return self.active

    def stop(self, reason=None):
        with self.stop_lock:
            with self.lock:
                if not self.active:
                    return None
                self.draining = True
                stopped = time.monotonic()
            self.queue.join()
            with self.lock:
                name = self.active
                self.active = None
                try:
                    self.db.commit()
                    path = self.root / name / "session.json"
                    meta = json.loads(path.read_text())
                    meta.update(
                        duration_s=stopped - self.started,
                        status="stopped",
                        error=self.error,
                        queue_drops=self.drops,
                    )
                    if reason:
                        meta["stop_reason"] = reason
                    write_json(path, meta)
                finally:
                    self.db.close()
                    self.db = None
                    self.draining = False
                return name

    def _save(self, session, kind, name, seconds, stamp, payload):
        if self.active is not None and self.db is not None and session == self.active:
            self.db.execute(
                "INSERT INTO samples VALUES(?,?,?,?,?)",
                (kind, name, seconds - self.started, stamp, payload),
            )

    def _work(self):
        while not self.stop_event.is_set():
            try:
                session, kind, name, seconds, stamp, value = self.queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                converted = kind == "raw_image"
                if kind == "raw_image":
                    from insight_capture.postprocess.gripper.extraction import (
                        decode_color_image,
                    )

                    bgr = decode_color_image(value, "sensor_msgs/msg/Image")
                    if bgr is None:
                        raise ValueError("无法解码 ROS Image")
                    ok, jpeg = cv2.imencode(".jpg", bgr)
                    if not ok:
                        raise ValueError("JPEG 编码失败")
                    kind, value = "image", jpeg.tobytes()
                head, display_value, raw = None, value, None
                vio_enabled = self.config.get("vio_enabled", True)
                if kind == "image" and name == "head" and converted:
                    # A raw ROS head image only became a JPEG just above.
                    head, display_value, raw = self._prepare_head(stamp, value)
                elif isinstance(value, Future):
                    # Usually finished already: it started when the frame arrived.
                    head, display_value, raw = value.result()
                    if not vio_enabled:
                        head = None
                with self.lock:
                    payload = (
                        display_value
                        if kind == "image"
                        else json.dumps(value, allow_nan=False).encode()
                    )
                    self._save(session, kind, name, seconds, stamp, payload)
                    if kind == "gripper" and not self.teleop_mode():
                        self.grippers[name] = {**value, "received": seconds}
                    if kind == "image" and (name == "head" or converted):
                        self.preview[name] = display_value
                    if kind == "image" and name == "head":
                        if self.history_generation != self.pose.generation:
                            self.history_generation = self.pose.generation
                            self.history.clear()
                            self.history_epoch += 1
                            if not self.active:
                                self.pose.reset_reference()
                        if self.reference_pending and session == self.active:
                            self.pose.reset_reference()
                        if self.teleop_mode():
                            # Live view only: the robot rows themselves are
                            # recorded and interpolated onto the head frames
                            # at export time.
                            self.observation = (
                                self.teleop.observation() if self.teleop is not None else {}
                            )
                        elif (
                            (vio_enabled and head is None)
                            or self.intrinsic is None
                            or self.imu_from_rgb is None
                        ):
                            self.observation = {
                                x: {
                                    "valid": False,
                                    "reason": "missing_head_pose_or_calibration",
                                }
                                for x in self.pose.config.targets
                            }
                        elif (
                            vio_enabled
                            and self.active
                            and self.pose.generation != self.session_generation
                        ):
                            self.error = "Insight9 VIO 重置或跳变，请停止后重新录制"
                            self.observation = {
                                x: {"valid": False, "reason": "head_vio_reset"}
                                for x in self.pose.config.targets
                            }
                        else:
                            if raw is None:
                                raise ValueError("无法解码头部图像")
                            corners, ids, _ = raw
                            detections = (
                                {}
                                if ids is None
                                else {
                                    int(i): np.asarray(c, np.float64).reshape(4, 2)
                                    for c, i in zip(corners, ids.reshape(-1))
                                }
                            )
                            generation = self.pose.generation
                            self.observation = self.pose.observe(
                                None,
                                self.intrinsic,
                                head,
                                self.imu_from_rgb,
                                seconds,
                                detections=detections,
                            )
                            if vio_enabled and generation != self.pose.generation:
                                self.observation = {
                                    x: {"valid": False, "reason": "head_vio_reset"}
                                    for x in self.pose.config.targets
                                }
                            if self.reference_pending and session == self.active:
                                path = self.root / self.active / "session.json"
                                meta = json.loads(path.read_text())
                                meta.update(
                                    reference_stamp_ns=stamp,
                                    reference_frame=GRAVITY_FRAME,
                                    reference_from_vio_world=self.pose.reference.tolist(),
                                    reference_from_rgb=self.pose.reference_camera.tolist(),
                                    imu_from_rgb=self.imu_from_rgb.tolist(),
                                )
                                write_json(path, meta)
                                self.reference_pending = False
                        self._save(
                            session,
                            "pose",
                            "arms",
                            seconds,
                            stamp,
                            json.dumps(self.observation).encode(),
                        )
                    if (
                        kind == "image"
                        and name == "head"
                        and not self.reference_pending
                        and (not self.active or session == self.active)
                        and seconds - self.history_time >= 0.1
                    ):
                        self.history_time = seconds
                        self.history_sequence += 1
                        self.history.append(
                            {
                                "seq": self.history_sequence,
                                "t": seconds,
                                "arms": self.observation,
                            }
                        )
                    if self.db and time.monotonic() - self.last_commit > 1:
                        self.db.commit()
                        self.last_commit = time.monotonic()
                self.error = None
            except Exception as exc:
                self.error = str(exc)
            finally:
                self.queue.task_done()

    def status(self):
        with self.lock:
            now = time.monotonic()
            return {
                "reconfiguring": self.reconfiguring,
                "source_states": {
                    key: (
                        {**value, "state": "waiting", "message": "等待数据恢复"}
                        if value["state"] == "ready"
                        and key in self.latest
                        and now - self.latest[key] > 2
                        else value
                    )
                    for key, value in list(self.source_states.items())
                },
                "source_rates_hz": {
                    key: round((len(recent) - 1) / (recent[-1] - recent[0]), 1)
                    if len(recent := [t for t in list(values) if now - t < 2]) > 1
                    and recent[-1] > recent[0]
                    else 0
                    for key, values in list(self.arrivals.items())
                },
                "arm_bindings": self.config["arms"],
                "grippers": {
                    side: {
                        **value,
                        "valid": value["valid"] and now - value["received"] < 1,
                    }
                    for side, value in (
                        self.teleop.grippers()
                        if self.teleop_mode() and self.teleop is not None
                        else self.grippers
                    ).items()
                },
                "capture_mode": self.config.get("capture_mode", "umi"),
                "record_name": self.config.get("record_name", ""),
                "teleop": self.teleop.status() if self.teleop is not None else None,
                "history_epoch": self.history_epoch,
                "fps": self.config.get("fps", 20),
                "vio_enabled": self.config.get("vio_enabled", True),
                "calibration": {
                    "intrinsic": self.intrinsic is not None,
                    "extrinsic": self.imu_from_rgb is not None,
                },
                "recording": self.active,
                "elapsed_s": now - self.started if self.active else 0,
                "error": self.error,
                "queue_drops": dict(self.drops),
                "sources_age_s": {
                    k: round(now - v, 2) for k, v in list(self.latest.items())
                },
                "calibrated": self.intrinsic is not None
                and self.imu_from_rgb is not None,
                "arms": self.observation
                if now - self.latest.get("image/head", 0) < 1
                else {},
                "camera_view": camera_view(self.pose.reference_camera, self.calibration),
                "streams": ["head"] + [x["name"] for x in self.config.get("rgb", [])],
            }

    def close(self):
        self.stop()
        self.stop_event.set()
        if self.sources is not None:
            self.sources.close()
        self.worker.join(2)
