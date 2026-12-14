"""Bounded input queue and one SQLite recording writer.

Head frames are heavy (JPEG decode, 90° rotation, re-encode, ArUco detection:
~70 ms on an Orin NX) while everything else only needs an INSERT. The stateless
part of each head frame therefore starts on a thread pool the moment it is
submitted, and the queue carries a future in its place; the single writer thread
keeps every stateful step (pose filter, reference, SQLite) in arrival order and
just collects the result. OpenCV releases the GIL, so the pool runs in parallel.

The tracking setting picks the frames ArUco localisation runs on: "rgb" detects
on every RGB head frame; "stereo" detects on Insight9's rectified infrared pair
instead (see stereo_pose.py), and the RGB head frame is then only rotated and
recorded, because the dataset still needs it. It is switched from the page
between recordings (set_tracking) and kept in _devices.json; capture.json's
head.tracking is only the default.

Outside a recording only head and infrared frames go through the queue: VIO,
encoder and USB camera samples have nothing left to do there once submit() has
updated the live state, and queueing ~370 of them a second only put the head
frames, and with them the live trajectory, behind them.
"""

import bisect
import json
import queue
import re
import sqlite3
import sys
import threading
import time
from collections import defaultdict, deque, namedtuple
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from insight_capture.runtime.mapping.geometry import matrix_from_pose

from . import camera_frames, profiles, rgb_pick, stereo_pose, table_marker
from .rgb_pick import NearestToHead

# Recording modes, switched on the page (app.py restarts into the new one):
# "split" (分离式) — the RDK X5 board records the devices onto its TF card and this
# host detects and solves (edge.py); "integrated" (一体式) — the devices hang off
# this host (or one board), which detects, solves and records.
def beijing_stamp(unix_s=None):
    """YYYYmmdd_HHMMSS in Beijing time (UTC+8, no DST) whatever this host's
    time zone: recording names match the times the page shows."""
    return time.strftime("%Y%m%d_%H%M%S", time.gmtime((time.time() if unix_s is None else unix_s) + 8 * 3600))


RECORD_MODES = {"split": "分离式", "integrated": "一体式"}
DEFAULT_EDGE = {"host": "192.168.127.10", "port": 8765}
from .pose import GRAVITY_FRAME, DirectPose, camera_view, marker_detector

# capture.json head keys the stereo option needs on top of the RGB ones.
STEREO_KEYS = ("left_topic", "right_topic", "left_info_topic", "right_info_topic", "left_frame")

# A head / infrared frame that waited longer than this for a pool worker is
# skipped instead of processed: while not recording it would only show the page
# a picture and a pose from the past (once 346 frames had piled up, results came
# ~10 s late, past the ~10 s of VIO the pose buffer keeps, so they were all "no
# VIO pose"); while recording an infrared pair that late still could not get its
# VIO in time. Recorded head frames are never skipped.
STALE_IDLE_S = 0.3
STALE_RECORDING_S = 2.0
# Not recording, with stereo tracking the head frame only feeds the page's
# tile, which polls 10 times a second: at most one frame per this period is
# processed.
IDLE_HEAD_PERIOD_S = 0.1

# capture.json "rgb_record": "head" (default) writes, per USB camera, only the
# frame nearest to each recorded head frame (rgb_pick.py); "all" writes every frame.
RGB_RECORD_MODES = rgb_pick.MODES

def spread(values):
    """{p50, p90, max, count} of the numbers in `values` (None skipped), or None."""
    values = sorted(v for v in values if v is not None)
    if not values:
        return None
    return {
        "p50": round(values[len(values) // 2], 1),
        "p90": round(values[min(len(values) - 1, int(len(values) * 0.9))], 1),
        "max": round(values[-1], 1),
        "count": len(values),
    }

# An uncompressed head frame (sensor_msgs/Image fields; data is a flat uint8
# array). Insight9's colour camera in an NV12 mode publishes no compressed topic.
RawImage = namedtuple("RawImage", "encoding height width step data")


def raw_bgr_gray(image, need_gray):
    """BGR for recording and, if asked, grayscale for detection from a RawImage.
    NV12 keeps its full-resolution luma plane first, which is the grayscale
    image as is."""
    encoding = image.encoding.lower()
    h, w, step, data = image.height, image.width, image.step, image.data
    if encoding in ("nv12", "nv21"):
        yuv = data[: step * h * 3 // 2].reshape(h * 3 // 2, step)[:, :w]
        bgr = cv2.cvtColor(
            yuv, cv2.COLOR_YUV2BGR_NV12 if encoding == "nv12" else cv2.COLOR_YUV2BGR_NV21
        )
        return bgr, (yuv[:h] if need_gray else None)
    rows = data[: step * h].reshape(h, step)
    if encoding in ("mono8", "8uc1"):
        gray = rows[:, :w]
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR), gray
    if encoding in ("bgr8", "rgb8"):
        pixels = rows[:, : w * 3].reshape(h, w, 3)
        bgr = pixels if encoding == "bgr8" else cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    elif encoding in ("bgra8", "rgba8"):
        pixels = rows[:, : w * 4].reshape(h, w, 4)
        bgr = cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR if encoding == "bgra8" else cv2.COLOR_RGBA2BGR)
    elif encoding in ("yuv422_yuy2", "yuyv", "yuy2"):
        bgr = cv2.cvtColor(rows[:, : w * 2].reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
    elif encoding in ("yuv422", "uyvy"):
        bgr = cv2.cvtColor(rows[:, : w * 2].reshape(h, w, 2), cv2.COLOR_YUV2BGR_UYVY)
    else:
        raise ValueError(f"不支持的头部彩色图编码：{image.encoding}")
    return bgr, (cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if need_gray else None)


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
        # The recording mode last chosen on the page (_record_mode.json) wins.
        # Never chosen: 一体式 (the page's 一体式录制 box starts ticked), unless
        # capture.json itself has an "edge" (a host set up for the board only).
        self.mode_path = self.root / "_record_mode.json"
        saved = self.saved_mode()
        overlay = profiles.split_overlay(self.config_path)
        self.template_edge = self.config.get("edge") or overlay.get("edge")
        self.mode_from_page = saved.get("mode") in RECORD_MODES
        if saved.get("mode") not in RECORD_MODES and self.config.get("edge"):
            saved = {**saved, "mode": "split"}
        if saved.get("mode") == "split":
            # 分离式: the board's own topics, cameras and rates (profiles/split.json)
            # over this host's capture.json.
            self.config = profiles.merge(self.config, overlay)
            self.config["edge"] = saved.get("edge") or self.template_edge or dict(DEFAULT_EDGE)
        elif saved.get("mode") == "integrated":
            self.config.pop("edge", None)
        self.record_mode = "split" if self.config.get("edge") else "integrated"
        board = self.config.get("edge") or saved.get("edge") or self.template_edge or DEFAULT_EDGE
        self.record_board = f"{board.get('host', DEFAULT_EDGE['host'])}:{int(board.get('port', DEFAULT_EDGE['port']))}"
        self.record_mode_note = saved.get("failed")  # a switch that did not start, for the page
        self.devices_path = self.root / "_devices.json"
        self.default_rgb = self.config.get("rgb", [])
        override = self.devices_path
        # 释放外设 on the page: the USB cameras and encoder serial ports are
        # left closed for other programs, also after a restart (_devices.json).
        self.peripherals_released = False
        if override.is_file():
            self.config.update(
                {
                    key: value
                    for key, value in json.loads(override.read_text()).items()
                    if key in ("rgb", "serial", "fps", "vio_enabled", "tracking", "capture_mode", "record_name")
                }
            )
            saved = json.loads(override.read_text())
            self.peripherals_released = bool(saved.get("peripherals_released"))
            if "table_marker_enabled" in saved and self.config.get("table_marker") is not None:
                self.config["table_marker"]["enabled"] = bool(saved["table_marker_enabled"])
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
        if self.config.get("rgb_record", "head") not in RGB_RECORD_MODES:
            raise ValueError('rgb_record 只能是 "head" 或 "all"')
        # The page's choice (_devices.json) over capture.json's default. It is
        # kept as head.tracking, so every session.json records the one it used.
        # "mono" is what older configs called the RGB option.
        tracking = self.config.pop("tracking", None) or self.config["head"].get("tracking", "rgb")
        tracking = "rgb" if tracking == "mono" else tracking
        if tracking not in ("rgb", "stereo"):
            raise ValueError('head.tracking 只能是 "rgb" 或 "stereo"')
        if tracking == "stereo" and self.stereo_missing():
            print(
                "[capture] head 缺少双目配置 " + ", ".join(self.stereo_missing()) + "，改用 RGB 定位",
                flush=True,
            )
            tracking = "rgb"
        self.tracking = tracking
        self.config["head"]["tracking"] = tracking
        problem = table_marker.problem(self.config)
        if problem:
            print("[capture] " + problem + "，桌面坐标系已关闭", flush=True)
            self.config["table_marker"]["enabled"] = False
        # 遥操作 needs the robot next to this host: not on a board setup.
        if self.config.get("capture_mode", "umi") not in ("umi", "teleop") or self.config.get("edge"):
            self.config["capture_mode"] = "umi"
        self.pose = DirectPose(self.config)
        # Table frame (table_marker.py): the live calibration, and the table
        # frame the live reference is in now (world_from_table), or None.
        self.table = table_marker.TableCalibrator()
        self.table_in_use = None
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
        # Per recording with rgb_record "head": which USB camera frames to write.
        self.rgb_pick = None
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
        # The preview JPEGs already made at preview size (head frames while not
        # recording); app.py serves preview[name] as it is when it is the same
        # object as preview_small[name], and shrinks it otherwise.
        self.preview_small = {}
        self.observation = {}
        self.intrinsic = None
        self.imu_from_rgb = None
        # Historical name above means VIO pose frame <- RGB, not necessarily
        # physical IMU <- RGB. Keep their origins separate.
        self.pose_from_imu = None
        # Stereo option: rectified pair calibration (stereo_pose.calibration,
        # filled by sources.py from the two infrared CameraInfo) and the TF
        # extrinsic IMU -> left infrared camera.
        self.stereo = None
        self.imu_from_left = None
        self.marker_geometry = stereo_pose.marker_geometry(self.config)
        # Newest infrared pair for the page's tile, (images and detections,
        # observation, note), and the JPEG last rendered from it.
        self.stereo_frame = None
        self.stereo_jpeg = None
        # Kept across frames by stereo_pose.solve(): each cube's last solved
        # pose, {target: (stamp_ns, rotation)}, which keeps a cube seen by one
        # camera from flipping to its mirrored pose, and each cube's recent
        # fits of the corner edge bias, {("_edge_bias", target): deque}.
        self.stereo_poses = {}
        self.stereo_limits = {
            "max_reprojection_error_px": float(
                self.config["cube_marker_relative_localization"].get(
                    "max_reprojection_error_px", 2.5
                )
            )
        }
        self.calibration = {}
        self.started = 0.0
        self.session_generation = 0
        self.last_commit = 0.0
        self.reference_pending = False
        # The ROS spin thread, the writer, the pool and the web server hand the
        # GIL back and forth hundreds of times a second. A thread that blocked
        # (on a lock, in rcl_wait, in an OpenCV call) waits for the GIL again,
        # by default up to 5 ms whenever another thread is busy in Python; the
        # spin thread managed only 25-66 of Insight9's 100 VIO samples a second.
        # 1 ms bounds that wait.
        sys.setswitchinterval(0.001)
        # Four workers keep up with a 30 fps head stream at ~70 ms per frame.
        self.head_pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="head")
        self.head_local = threading.local()
        # Signalled by sources.py after every VIO sample, for frames waiting on one.
        self.vio_arrived = threading.Condition()
        # When the newest valid VIO sample arrived (monotonic) and its stamp.
        self.vio_received = 0.0
        self.vio_newest = 0
        # For status()["vio_lookup"]: recent VIO stamps; per localisation frame,
        # how far its stamp was ahead of the newest VIO sample when it arrived,
        # and how its head pose lookup went (_lookup_head); invalid VIO samples.
        self.vio_stamps = deque(maxlen=1000)
        self.vio_ahead = deque(maxlen=300)
        self.vio_lookups = deque(maxlen=300)
        self.vio_invalid = 0
        # For status()["pipeline"]: per stage, the last 300 durations in ms
        # (wait = arrival -> a pool worker starts it), and frames not processed.
        self.timing = defaultdict(lambda: deque(maxlen=300))
        self.skipped = {"stereo": 0, "head": 0, "head_idle": 0}
        self.head_idle_submitted = 0.0
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()

    def submit(self, kind, name, stamp_ns, value, received=None):
        now = time.monotonic() if received is None else received
        if self.draining or self.reconfiguring or self.stop_event.is_set():
            return
        if kind == "stereo" and self.tracking != "stereo":
            return  # still in flight after switching back to RGB tracking
        key = ("image" if kind == "raw_image" else kind) + "/" + name
        self.latest[key] = now
        self.arrivals[key].append(now)
        if kind == "vio":
            # Only valid samples get here (sources.py drops the others).
            self.vio_received = now
            self.vio_newest = int(stamp_ns)
            self.vio_stamps.append(self.vio_newest)
        elif self.vio_newest and (
            kind == "stereo"
            or (name == "head" and kind in ("image", "raw_image") and self.tracking == "rgb")
        ):
            # A localisation frame: how far VIO trails it, in ms.
            self.vio_ahead.append((int(stamp_ns) - self.vio_newest) / 1e6)
        if kind in ("image", "raw_image", "vio", "stereo"):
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
        if kind == "gripper" and not self.teleop_mode():
            # The page's live readout (status()); the writer only records it.
            # In 遥操作 the openings come from the robot (teleop.Link).
            with self.lock:
                self.grippers[name] = {**value, "received": now}
        session = self.active if now >= self.started else None
        if session is None and (
            kind in ("vio", "gripper") or (kind == "image" and name != "head")
        ):
            # Not recording: nothing is left to do with this sample (VIO is
            # already in the pose buffer, the encoder reading and the USB
            # preview were just updated), so it does not wait in the queue.
            return
        recording = session is not None
        if kind == "image" and name == "head":
            # With stereo tracking the RGB frame is only rotated for recording.
            detect = self.tracking == "rgb"
            if not recording and not detect:
                if now - self.head_idle_submitted < IDLE_HEAD_PERIOD_S:
                    self.skipped["head_idle"] += 1
                    return
                self.head_idle_submitted = now
            value = self.head_pool.submit(self._prepare_head, value, detect, now, recording)
        elif kind == "stereo":
            left, right = value
            value = self.head_pool.submit(
                self._prepare_stereo, int(stamp_ns), left, right, now, recording
            )
        try:
            self.queue.put_nowait((session, kind, name, now, int(stamp_ns), value))
        except queue.Full:
            if isinstance(value, Future):
                value.cancel()
            key = kind + "/" + name
            self.drops[key] = self.drops.get(key, 0) + 1

    def vio_added(self):
        """Called by sources.py once VIO samples are buffered."""
        with self.vio_arrived:
            self.vio_arrived.notify_all()

    def _lookup_head(self, stamp, arrived):
        """Head pose at a localisation frame's stamp, interpolated from VIO.

        The VIO sample after the stamp may still be in flight: Insight9 computes
        VIO from these very infrared images, so it trails them. The writer waits
        for it on a condition until head.vio_wait_ms (capture.json, default 300)
        after the frame arrived (`arrived`, monotonic). This used to be a 100 ms
        wait on the pool, started right after the stereo solve; once the solve
        took a few ms instead of tens, VIO trailing the images by ~100 ms ran
        out that wait and left frames without a head pose. Frames come through
        here in order, so a frame that waited lets the next ones find theirs.
        Each lookup's outcome goes into status()["vio_lookup"]."""
        head = self.pose.buffer.lookup(stamp)
        if head is not None:
            self.vio_lookups.append(("hit", 0.0, None, None))
            return head
        started = time.monotonic()
        deadline = arrived + float(self.config["head"].get("vio_wait_ms", 300)) / 1000
        outcome = "timeout"
        with self.vio_arrived:
            while head is None:
                now = time.monotonic()
                if now - self.vio_received > 0.5:
                    # VIO is not arriving at all (stopped, or the device is
                    # resetting it): waiting would only stall the writer.
                    outcome = "no_vio"
                    break
                if now >= deadline:
                    break
                self.vio_arrived.wait(deadline - now)
                head = self.pose.buffer.lookup(stamp)
        waited = (time.monotonic() - started) * 1000
        if head is not None:
            self.vio_lookups.append(("waited", waited, None, None))
            return head
        # Why not: the frame's lead over the newest VIO sample (> 0: VIO had not
        # reached it yet) and the gap between the VIO samples around its stamp.
        stamps = sorted(self.vio_stamps)
        ahead = (stamp - stamps[-1]) / 1e6 if stamps else None
        k = bisect.bisect_left(stamps, stamp)
        gap = (stamps[k] - stamps[k - 1]) / 1e6 if 0 < k < len(stamps) else None
        self.vio_lookups.append((outcome, waited, ahead, gap))
        return None

    def _vio_summary(self):
        """status()["vio_lookup"], over the last 300 localisation frames:
        outcomes (hit: VIO was there, waited: it came in time, timeout: not
        within head.vio_wait_ms of the frame's arrival, no_vio: no VIO for
        0.5 s), how long the frames that waited waited, how far a frame's stamp
        was ahead of the newest VIO sample when it arrived (how much VIO trails
        the images), and for the failed lookups that lead at the end and the
        gap between the VIO samples around the frame."""
        lookups = list(self.vio_lookups)
        outcomes = {}
        for outcome, *_ in lookups:
            outcomes[outcome] = outcomes.get(outcome, 0) + 1
        failed = [x for x in lookups if x[0] in ("timeout", "no_vio")]
        return {
            "frames": len(lookups),
            "outcomes": outcomes,
            "wait_limit_ms": float(self.config["head"].get("vio_wait_ms", 300)),
            "waited_ms": spread(x[1] for x in lookups if x[0] == "waited"),
            "frame_ahead_of_vio_ms": spread(list(self.vio_ahead)),
            "failed_ahead_ms": spread(x[2] for x in failed),
            "failed_gap_ms": spread(x[3] for x in failed),
            "invalid_vio_samples": self.vio_invalid,
        }

    def _pipeline_summary(self):
        """status()["pipeline"]: where a frame's time goes, over the last 300
        of each (ms): waiting for a pool worker, the infrared pair's ArUco
        detection and stereo solve, the head frame's decode / rotate / encode,
        the worker thread's own CPU time for the whole frame, the writer's
        observe(), and arrival -> pose result. skipped: frames not processed
        (too old: STALE_*_S; head_idle: in between IDLE_HEAD_PERIOD_S)."""
        return {
            **{key: spread(list(values)) for key, values in list(self.timing.items())},
            "skipped": dict(self.skipped),
        }

    def _prepare_head(self, value, detect=True, arrived=None, recording=True):
        """Everything about one head frame that does not depend on earlier frames.

        detect=False (stereo tracking): the frame is only rotated for
        recording / preview, with no ArUco detection. The flag is returned too:
        a frame queued before a switch to RGB tracking has no detections and
        must not be taken for a failed decode.

        value is the JPEG of a compressed head topic or a RawImage; either way
        the recorded copy is a rotated JPEG. The head pose is looked up later,
        by the writer (_lookup_head).

        arrived (monotonic, from submit()) / recording: a frame that is not
        being recorded and waited more than STALE_IDLE_S for this worker is not
        processed; None is returned and the writer skips it."""
        started, cpu = time.monotonic(), time.thread_time()
        # Teleop poses come from the robot: no cubes to look for.
        detect = detect and not self.teleop_mode()
        if arrived is not None:
            self.timing["head_wait"].append((started - arrived) * 1000)
            if not recording and started - arrived > STALE_IDLE_S:
                return None
        # Not recording, the JPEG only feeds the page's tile, which app.py
        # shrinks to half size anyway: make it at half size here (a quarter of
        # the pixels to rotate and encode, and with stereo tracking libjpeg
        # decodes straight to half size), and the writer marks it as already
        # shrunk (preview_small). Recorded frames keep full resolution.
        small = not recording and arrived is not None
        # Insight9 is mounted rotated; rotate only the copy that gets
        # recorded/previewed/exported. ArUco detection keeps the un-rotated
        # decode, so the intrinsics/extrinsic calibration (tied to the camera's
        # physical, un-rotated frame) stays valid.
        if isinstance(value, RawImage):
            bgr, gray = raw_bgr_gray(value, detect)
            display = None  # no JPEG yet: one that fails to encode is not recorded
        else:
            display = value
            reduced = small and not detect  # detection needs the full image
            bgr = cv2.imdecode(
                np.frombuffer(value, np.uint8),
                cv2.IMREAD_REDUCED_COLOR_2 if reduced else cv2.IMREAD_COLOR,
            )
            gray = None if bgr is None or not detect else cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        detections = None
        small = small and bgr is not None
        if bgr is not None:
            shown, params = bgr, []
            if small:
                if detect or isinstance(value, RawImage):
                    shown = cv2.resize(
                        bgr, (bgr.shape[1] // 2, bgr.shape[0] // 2), interpolation=cv2.INTER_AREA
                    )
                params = [cv2.IMWRITE_JPEG_QUALITY, 80]  # what app.py's shrink uses
            ok, jpeg = cv2.imencode(".jpg", cv2.rotate(shown, cv2.ROTATE_90_CLOCKWISE), params)
            if ok:
                display = jpeg.tobytes()
            else:
                small = False
            if detect:
                detections = self._head_detector().detectMarkers(gray)
        if display is None:
            raise ValueError("头部图像 JPEG 编码失败")
        if arrived is not None:
            self.timing["head_prepare"].append((time.monotonic() - started) * 1000)
            self.timing["head_cpu"].append((time.thread_time() - cpu) * 1000)
        return display, detections, detect, small

    def _prepare_stereo(self, stamp, left, right, arrived=None, recording=True):
        """One infrared pair's ArUco detection in both images and stereo cube
        solve (the head pose is looked up later, by the writer). Returns
        (left-image corners for observe(), info, (left, right, left markers,
        right markers) for the page's tile), or None for a pair that waited
        more than STALE_IDLE_S (STALE_RECORDING_S while recording) for this
        worker: it is not processed and the writer skips it."""
        started, cpu = time.monotonic(), time.thread_time()
        if arrived is not None:
            self.timing["stereo_wait"].append((started - arrived) * 1000)
            if started - arrived > (STALE_RECORDING_S if recording else STALE_IDLE_S):
                return None
        stereo = self.stereo
        corners, info, seen_left, seen_right = None, {}, {}, {}
        if stereo is not None:
            detector = self._head_detector()
            seen_left = stereo_pose.detections(detector.detectMarkers(left))
            seen_right = stereo_pose.detections(detector.detectMarkers(right))
            detected = time.monotonic()
            self.timing["stereo_detect"].append((detected - started) * 1000)
            corners, info = stereo_pose.solve(
                seen_left,
                seen_right,
                stereo,
                self.marker_geometry,
                self.stereo_limits,
                self.stereo_poses,
                stamp,
            )
            self.timing["stereo_solve"].append((time.monotonic() - detected) * 1000)
            self.timing["stereo_cpu"].append((time.thread_time() - cpu) * 1000)
        return corners, info, (left, right, seen_left, seen_right)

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

    def _left_from_rgb(self):
        if self.imu_from_left is None or self.imu_from_rgb is None:
            return None
        return np.linalg.inv(self.imu_from_left) @ self.imu_from_rgb

    def _reference_rgb(self):
        """The RGB camera's pose in the recording reference frame.

        With stereo tracking observe() runs on the left infrared camera, so its
        reference_camera is that camera; the RGB pose follows from the fixed
        left -> RGB extrinsic, which keeps reference_from_rgb meaning the same
        in both options."""
        reference = self.pose.reference_camera
        if reference is None or self.tracking != "stereo":
            return reference
        left_from_rgb = self._left_from_rgb()
        return None if left_from_rgb is None else reference @ left_from_rgb

    def stereo_missing(self):
        """capture.json head keys the stereo option still lacks."""
        return [key for key in STEREO_KEYS if key not in self.config["head"]]

    def set_tracking(self, tracking):
        """Switch localisation between the RGB head frame ("rgb") and the
        infrared pair ("stereo"); only between recordings. sources.py binds or
        drops the infrared subscriptions within a second."""
        tracking = "rgb" if tracking == "mono" else tracking
        if tracking not in ("rgb", "stereo"):
            raise ValueError('定位方式只能是 "rgb" 或 "stereo"')
        if tracking == "stereo" and self.stereo_missing():
            raise ValueError(
                "capture.json 的 head 缺少双目配置：" + ", ".join(self.stereo_missing())
            )
        with self.lock:
            if self.active or self.draining or self.reconfiguring:
                raise ValueError("录制中或正在切换设备，不能切换定位方式")
            if tracking == self.tracking:
                return
            self.tracking = tracking
            self.config["head"]["tracking"] = tracking
            # Poses so far came from the other camera: restart the live
            # trajectory, the pose filter and the reference from the next frame.
            self.observation = {}
            self.history.clear()
            self.history_epoch += 1
            self.pose.previous.clear()
            self.pose.reset_reference()
            self.table_in_use = None  # the writer puts the table frame back, for the new camera
            self.stereo_frame = self.stereo_jpeg = None
            if tracking == "rgb":
                # The infrared pair stops; it should not linger as a stale source.
                for table in (self.latest, self.arrivals, self.source_states):
                    table.pop("stereo/head", None)

    def set_table_marker(self, enabled):
        """The page's 桌面坐标系 switch: recordings from now on (and the live
        view once calibrated) use the table frame. capture.json sets the
        marker's id and size; without a table_marker section, id 0 and 15 cm."""
        with self.lock:
            value = self.config.setdefault("table_marker", {"id": 0, "size_m": 0.15})
            if enabled and table_marker.problem(self.config):
                raise ValueError(table_marker.problem(self.config))
            value["enabled"] = bool(enabled)
            if enabled:
                self.table.request()
        self.save_devices()

    def request_table_calibration(self):
        """The page's 标定桌面码 button: calibrate again from the next frames."""
        if table_marker.settings(self.config) is None:
            raise ValueError("请先勾选「桌面坐标系」")
        if self.active:
            raise ValueError("录制中不能重新标定：这条录制的坐标系在开始时已定下")
        self.table.request()

    def table_status(self):
        value = self.config.get("table_marker") or {}
        state = {
            "enabled": bool(value.get("enabled")),
            "id": int(value.get("id", 0)),
            "size_m": float(value.get("size_m", 0.15)),
            "problem": table_marker.problem(self.config),
            "in_use": self.table_in_use is not None,
        }
        if table_marker.settings(self.config) is not None:
            state.update(self.table.state(self.pose.generation))
        return state

    def _table_sample(self, stereo, raw, view, head, vio_enabled):
        """Offer this localisation frame's view of the table marker to the
        live calibration while it is collecting (table_marker.py)."""
        settings = table_marker.settings(self.config)
        if settings is None or not self.table.collecting(self.pose.generation):
            return
        if vio_enabled and head is None:
            return
        # Insight9's VIO world is gravity aligned with z up; without VIO the
        # world is the IMU frame and "up" is the accelerometer's.
        up = np.array([0.0, 0.0, 1.0]) if head is not None else self.pose.gravity_up
        if up is None:
            return
        sample = None
        if stereo:
            if view is None or self.stereo is None or self.imu_from_left is None:
                return
            sample = table_marker.sample_from_pair(
                view[2], view[3], self.stereo, settings["id"], settings["size_m"]
            )
            extrinsic = self.imu_from_left
        else:
            if raw is None or self.intrinsic is None or self.imu_from_rgb is None:
                return
            corners, ids, _ = raw
            for corner, marker_id in zip(corners, () if ids is None else ids.reshape(-1)):
                if int(marker_id) == settings["id"]:
                    sample = table_marker.sample_from_image(
                        np.asarray(corner, np.float64).reshape(4, 2), self.intrinsic, settings["size_m"]
                    )
            extrinsic = self.imu_from_rgb
        if sample is None:
            self.table.offer(None, up, self.pose.generation)
            return
        world_from_imu = np.eye(4) if head is None else matrix_from_pose(head)
        self.table.offer(
            table_marker.to_world(sample, world_from_imu @ extrinsic),
            up,
            self.pose.generation,
            float(np.linalg.norm(sample[0])),
        )

    def _table_world(self):
        """world_from_table for the live reference, or None (off, or not
        calibrated since the last VIO reset)."""
        if table_marker.settings(self.config) is None:
            return None
        return self.table.frame(self.pose.generation)

    def _use_table(self, world_from_table, head, extrinsic):
        """Put the reference into the table frame (pose.observe() then keeps
        it: it only sets a reference when there is none)."""
        reference = np.linalg.inv(world_from_table)
        world_from_imu = np.eye(4) if head is None else matrix_from_pose(head)
        self.pose.reset_reference()
        self.pose.reference = reference
        self.pose.reference_camera = reference @ world_from_imu @ extrinsic
        self.table_in_use = world_from_table

    def saved_mode(self):
        try:
            value = json.loads(self.mode_path.read_text())
        except (OSError, ValueError):
            return {}
        return value if isinstance(value, dict) else {}

    def switch_record_mode(self, target, failed=None):
        """Make `target` the recording mode of the next start (app.py restarts
        right after). Each mode keeps its own device bindings, since its cameras
        and encoders hang off another machine: this mode's go into
        _record_mode.json and the target's come back into _devices.json. The
        first time there are none: the current ones stay, to be rebound on the
        device panel. fps, VIO, tracking and the table frame are shared."""
        if target not in RECORD_MODES:
            raise ValueError("录制方式只能是 split（分离式）或 integrated（一体式）")
        if target == self.record_mode:
            raise ValueError(f"已经是{RECORD_MODES[target]}录制")
        saved = self.saved_mode()
        devices_path = self.root / "_devices.json"
        try:
            current = json.loads(devices_path.read_text())
        except (OSError, ValueError):
            current = {}
        template = json.loads(self.config_path.read_text())
        bindings = dict(saved.get("devices") or {})
        # This host's own bindings (in split mode capture.config holds the board's
        # while it is connected; the file has what was last applied here).
        bindings[self.record_mode] = {key: current.get(key, template.get(key, [])) for key in ("rgb", "serial")}
        value = {
            "mode": target,
            "edge": self.config.get("edge") or saved.get("edge") or self.template_edge or dict(DEFAULT_EDGE),
            "devices": bindings,
        }
        if failed:
            value["failed"] = failed
        write_json(self.mode_path, value)
        if target in bindings:
            write_json(devices_path, {**current, **bindings[target]})

    def save_devices(self):
        """Keep the page's settings in _devices.json, which overrides
        capture.json at the next start."""
        write_json(
            self.devices_path,
            {
                **{key: self.config.get(key, []) for key in ("rgb", "serial")},
                "fps": self.config.get("fps", 20),
                "vio_enabled": self.config.get("vio_enabled", True),
                "capture_mode": self.config.get("capture_mode", "umi"),
                "record_name": self.config.get("record_name", ""),
                "tracking": self.tracking,
                "table_marker_enabled": bool((self.config.get("table_marker") or {}).get("enabled")),
                "peripherals_released": self.peripherals_released,
            },
        )

    def stereo_preview(self):
        """JPEG for the page's infrared tile (stereo_pose.draw), rendered on
        request from the newest pair the writer kept: it costs nothing while
        no page shows it, several pages share one rendering, and it is redrawn
        at most 10 times a second, which is plenty for watching."""
        frame = self.stereo_frame
        if frame is None:
            return None
        now = time.monotonic()
        cached = self.stereo_jpeg
        if cached is not None and (cached[0] is frame or now - cached[2] < 0.1):
            return cached[1]
        view, observation, note = frame
        jpeg = stereo_pose.draw(
            *view, observation, self.config["arms"], self.marker_geometry, note
        )
        self.stereo_jpeg = (frame, jpeg, now)
        return jpeg

    def history_since(self, after):
        """(epoch, live trajectory rows with seq > after) for the page.

        Rows are appended with increasing seq, so only the new tail is walked:
        scanning all 2400 rows under the lock on every poll kept the writer,
        which needs the same lock for every sample, waiting."""
        rows = []
        with self.lock:
            for row in reversed(self.history):
                if row["seq"] <= after:
                    break
                rows.append(row)
            epoch = self.history_epoch
        rows.reverse()
        return epoch, rows

    def source_state(self, key, state, message="", device=None):
        if key == "vio/head" and state == "invalid":
            self.vio_invalid += 1  # status()["vio_lookup"]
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
                    self.preview_small.pop(key.split("/", 1)[1], None)
                elif key == "stereo/head":
                    self.stereo_frame = None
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
            if self.peripherals_released and (self.config.get("rgb") or self.config.get("serial")):
                raise ValueError("相机和编码器已释放给其他程序，请先在“设备连接与端口”里点“连接外设”")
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
                if (
                    camera_frames.USE_PHYSICAL_IMU_EXTRINSIC
                    and self.config["head"].get("physical_imu_frame")
                    and self.pose_from_imu is None
                ):
                    raise ValueError("等待 VIO 跟踪帧与物理 IMU 之间的 TF 外参")
                if self.tracking == "stereo" and (
                    time.monotonic() - self.latest.get("stereo/head", 0) > 2
                    or self.stereo is None
                    or self.imu_from_left is None
                ):
                    raise ValueError("等待 Insight9 左右红外图、红外内参和 IMU→左红外外参")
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
            stamp = beijing_stamp()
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
            self.rgb_pick = (
                NearestToHead() if self.config.get("rgb_record", "head") == "head" else None
            )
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
                        "tracking": self.tracking,
                        # Older recordings (no key) wrote every USB camera frame.
                        "rgb_record": "head" if self.rgb_pick is not None else "all",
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
                try:
                    if self.rgb_pick is not None:
                        # Head frames at the very end, still waiting on a later camera frame.
                        for camera, seconds, (stamp, payload) in self.rgb_pick.flush():
                            self._save(name, "image", camera, seconds, stamp, payload)
                        self.rgb_pick = None
                finally:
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

    def _recording(self, session):
        """Whether a sample queued for `session` is written to the database."""
        return self.active is not None and self.db is not None and session == self.active

    def _save(self, session, kind, name, seconds, stamp, payload):
        if self._recording(session):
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
                head, display_value, raw, stereo_info = None, value, None, {}
                detected, view, small = False, None, False
                vio_enabled = self.config.get("vio_enabled", True)
                if kind == "image" and name == "head" and converted:
                    # A raw ROS head image only became a JPEG just above.
                    display_value, raw, detected, small = self._prepare_head(
                        value, self.tracking == "rgb"
                    )
                elif isinstance(value, Future):
                    # Usually finished already: it started when the frame arrived.
                    result = value.result()
                    if result is None:
                        # Waited too long for a pool worker (see STALE_IDLE_S).
                        self.skipped["stereo" if kind == "stereo" else "head"] += 1
                        if kind == "stereo" and self._recording(session):
                            # A gap in this recording's poses: counted where
                            # status() reports dropped samples.
                            self.drops["stereo/head(stale)"] = (
                                self.drops.get("stereo/head(stale)", 0) + 1
                            )
                        continue
                    if kind == "stereo":
                        raw, stereo_info, view = result
                    else:
                        display_value, raw, detected, small = result
                if vio_enabled and (kind == "stereo" or detected):
                    # A localisation frame: the head pose at its stamp, waited
                    # for here (in arrival order, outside the lock).
                    head = self._lookup_head(stamp, seconds)
                with self.lock:
                    # Read under the lock, which set_tracking() holds while switching.
                    stereo = self.tracking == "stereo"
                    # The frames localisation runs on: the infrared pair with
                    # stereo tracking, otherwise the RGB head frames detected on.
                    pose_frame = (
                        kind == "stereo"
                        if stereo
                        else kind == "image" and name == "head" and detected
                    )
                    # Payloads are only built for samples that get written.
                    recording = self._recording(session)
                    if kind != "stereo" and recording:
                        # The infrared pair only localises; it is not recorded.
                        payload = (
                            display_value
                            if kind == "image"
                            else json.dumps(value, allow_nan=False).encode()
                        )
                        if kind == "image" and self.rgb_pick is not None:
                            # USB camera frames: only the one nearest to each head frame.
                            picked = (
                                self.rgb_pick.head(seconds)
                                if name == "head"
                                else self.rgb_pick.frame(name, seconds, (stamp, payload))
                            )
                            if name == "head":
                                self._save(session, kind, name, seconds, stamp, payload)
                            for camera, t, (camera_stamp, camera_payload) in picked:
                                self._save(session, "image", camera, t, camera_stamp, camera_payload)
                        else:
                            self._save(session, kind, name, seconds, stamp, payload)
                    if kind == "image" and (name == "head" or converted):
                        self.preview[name] = display_value
                        if small:
                            # Already at preview size: app.py serves it as it is.
                            self.preview_small[name] = display_value
                    if pose_frame:
                        if stereo:
                            intrinsic = (
                                None
                                if self.stereo is None
                                else stereo_pose.left_intrinsic(self.stereo)
                            )
                            extrinsic = self.imu_from_left
                        else:
                            intrinsic, extrinsic = self.intrinsic, self.imu_from_rgb
                        self._table_sample(stereo, raw, view, head, vio_enabled)
                        if self.history_generation != self.pose.generation:
                            self.history_generation = self.pose.generation
                            self.history.clear()
                            self.history_epoch += 1
                            if not self.active:
                                self.pose.reset_reference()
                                self.table_in_use = None
                        table_world = self._table_world()
                        # The table frame needs this frame's head pose to place
                        # the camera in it; without one it waits a frame.
                        table_ready = (
                            table_world is not None
                            and extrinsic is not None
                            and (head is not None or not vio_enabled)
                        )
                        if self.reference_pending and session == self.active:
                            if table_ready:
                                self._use_table(table_world, head, extrinsic)
                            else:
                                self.pose.reset_reference()
                                self.table_in_use = None
                        elif not self.active and table_world is not self.table_in_use and (
                            table_ready or table_world is None
                        ):
                            # Live view: into the table frame once calibrated,
                            # back to the gravity frame when switched off.
                            if table_world is not None:
                                self._use_table(table_world, head, extrinsic)
                            else:
                                self.pose.reset_reference()
                                self.table_in_use = None
                            self.history.clear()
                            self.history_epoch += 1
                        missing = None
                        if self.teleop_mode():
                            pass  # the robot gives the poses (below)
                        elif (
                            intrinsic is None
                            or extrinsic is None
                            # stereo calibration arrived after this pair was solved
                            or (stereo and raw is None)
                        ):
                            missing = "missing_calibration"
                        elif vio_enabled and head is None:
                            missing = "missing_head_pose"
                        if self.teleop_mode():
                            # Live view only: the robot rows themselves are
                            # recorded and interpolated onto the head frames
                            # at export time.
                            self.observation = (
                                self.teleop.observation() if self.teleop is not None else {}
                            )
                        elif missing:
                            self.observation = {
                                x: {"valid": False, "reason": missing}
                                for x in self.pose.config.targets
                            }
                            if stereo:
                                # The page still shows how the solve went.
                                self.observation = self._with_stereo_info(
                                    self.observation, stereo_info
                                )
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
                            if stereo:
                                # Corners of every stereo-solved cube, projected
                                # into the left infrared image (stereo_pose.py).
                                detections = raw
                            else:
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
                            observed = time.monotonic()
                            self.observation = self.pose.observe(
                                None,
                                intrinsic,
                                head,
                                extrinsic,
                                seconds,
                                detections=detections,
                            )
                            self.timing["observe"].append((time.monotonic() - observed) * 1000)
                            if stereo:
                                self.observation = self._with_stereo_info(
                                    self.observation, stereo_info
                                )
                            if vio_enabled and generation != self.pose.generation:
                                self.observation = {
                                    x: {"valid": False, "reason": "head_vio_reset"}
                                    for x in self.pose.config.targets
                                }
                            reference_rgb = self._reference_rgb()
                            if (
                                self.reference_pending
                                and session == self.active
                                and reference_rgb is not None
                            ):
                                path = self.root / self.active / "session.json"
                                meta = json.loads(path.read_text())
                                meta.update(
                                    reference_stamp_ns=stamp,
                                    reference_frame=GRAVITY_FRAME,
                                    reference_from_vio_world=self.pose.reference.tolist(),
                                    reference_from_rgb=reference_rgb.tolist(),
                                    **camera_frames.recording_extrinsics(
                                        self.config["head"], self.imu_from_rgb, self.pose_from_imu
                                    ),
                                    tracking=self.tracking,
                                )
                                table = table_marker.settings(self.config)
                                if self.table_in_use is not None and table is not None:
                                    meta.update(
                                        reference_frame=table_marker.frame_text(table),
                                        table_marker={
                                            **table,
                                            "found": True,
                                            "live": True,
                                            **{
                                                k: v
                                                for k, v in self.table.state(self.pose.generation).items()
                                                if k not in ("state", "age_s")
                                            },
                                        },
                                    )
                                if stereo:
                                    meta.update(
                                        reference_from_left=self.pose.reference_camera.tolist(),
                                        imu_from_left=self.imu_from_left.tolist(),
                                        stereo=self.stereo,
                                    )
                                write_json(path, meta)
                                self.reference_pending = False
                        if kind == "stereo":
                            self.stereo_frame = (
                                view,
                                self.observation,
                                "waiting for infrared CameraInfo" if raw is None else None,
                            )
                        if recording:
                            self._save(
                                session,
                                "pose",
                                "arms",
                                seconds,
                                stamp,
                                json.dumps(self.observation).encode(),
                            )
                    if (
                        pose_frame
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
                    if pose_frame:
                        # Frame arrival -> its pose result is ready for the page.
                        self.timing["latency"].append((time.monotonic() - seconds) * 1000)
                    if self.db and time.monotonic() - self.last_commit > 1:
                        self.db.commit()
                        self.last_commit = time.monotonic()
                self.error = None
            except Exception as exc:
                self.error = str(exc)
            finally:
                self.queue.task_done()

    def _with_stereo_info(self, observation, info):
        """Attach the stereo solve's result to observe()'s per-cube output.

        A cube the stereo solve rejected never reached observe(), which then
        reports it as unseen; put the real reason back. Valid cubes get the
        stereo reprojection error, since observe() itself saw exact points."""
        result = {}
        for target, value in observation.items():
            value = dict(value)
            extra = info.get(target)
            if extra:
                if not value.get("valid") and "reason" in extra:
                    value["reason"] = extra["reason"]
                value["stereo"] = extra
            result[target] = value
        return result

    def status(self):
        now = time.monotonic()
        # Arrival rates over the last 2 s, worked out before taking the lock the
        # writer needs for every sample. Each deque is appended in time order,
        # so the 2 s window starts at a bisection instead of a Python loop over
        # all 500 entries of every source.
        rates = {}
        for key, values in list(self.arrivals.items()):
            times = list(values)
            recent = times[bisect.bisect_right(times, now - 2) :]
            rates[key] = (
                round((len(recent) - 1) / (recent[-1] - recent[0]), 1)
                if len(recent) > 1 and recent[-1] > recent[0]
                else 0
            )
        pool_queue = getattr(self.head_pool, "_work_queue", None)
        vio_lookup = self._vio_summary()
        pipeline = self._pipeline_summary()
        with self.lock:
            stereo = self.tracking == "stereo"
            return {
                "reconfiguring": self.reconfiguring,
                "peripherals_released": self.peripherals_released,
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
                "source_rates_hz": rates,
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
                "tracking": self.tracking,
                "stereo_configured": not self.stereo_missing(),
                "calibration": {
                    "intrinsic": self.intrinsic is not None,
                    "extrinsic": self.imu_from_rgb is not None,
                    "physical_imu_extrinsic": self.pose_from_imu is not None,
                    "stereo_intrinsic": self.stereo is not None,
                    "stereo_extrinsic": self.imu_from_left is not None,
                },
                "recording": self.active,
                "elapsed_s": now - self.started if self.active else 0,
                "error": self.error,
                "queue_drops": dict(self.drops),
                # Backlog right now: samples waiting for the writer, and head /
                # infrared frames waiting for a pool worker.
                "queue_size": self.queue.qsize(),
                "head_pool_pending": None if pool_queue is None else pool_queue.qsize(),
                "vio_lookup": vio_lookup,
                "pipeline": pipeline,
                "sources_age_s": {
                    k: round(now - v, 2) for k, v in list(self.latest.items())
                },
                "calibrated": self.intrinsic is not None
                and self.imu_from_rgb is not None
                and (
                    not camera_frames.USE_PHYSICAL_IMU_EXTRINSIC
                    or not self.config["head"].get("physical_imu_frame")
                    or self.pose_from_imu is not None
                )
                and (not stereo or (self.stereo is not None and self.imu_from_left is not None)),
                "arms": self.observation
                if now - self.latest.get("stereo/head" if stereo else "image/head", 0) < 1
                else {},
                "camera_view": camera_view(self._reference_rgb(), self.calibration),
                "streams": ["head"] + [x["name"] for x in self.config.get("rgb", [])],
                "table_marker": self.table_status(),
                "record_mode": self.record_mode,
                "record_board": self.record_board,
                # A switch that did not start, for the page to say so: only for a while.
                "record_mode_note": self.record_mode_note
                if self.record_mode_note and time.time() - self.record_mode_note.get("unix", 0) < 600
                else None,
            }

    def close(self):
        self.stop()
        self.stop_event.set()
        if self.sources is not None:
            self.sources.close()
        self.worker.join(2)
