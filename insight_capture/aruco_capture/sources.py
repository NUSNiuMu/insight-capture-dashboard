"""ROS head input, optional USB/ROS RGB and line-based serial widths.

This is the local mode, with every device on this host. With "edge" in
capture.json the devices sit on the RDK X5 board instead and edge.py feeds
Capture; it shares the encoder line parser (handle_serial_line) and the
binding checks (validate_bindings) from here.
"""

import json
import copy
import os
import select
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

from insight_capture.runtime.mapping.geometry import PoseSample, matrix_from_transform
from .devices import local_device, scan_devices, valid_device
from .capture import RawImage, write_json
from . import camera_frames, encoder_line, stereo_pose
from .v4l2_reader import HEADER as FRAME_HEADER
from .v4l2_reader import command_args as reader_args

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
# Started by file path: the reader needs only the standard library, so the
# package (and whatever its __init__ imports) is not loaded per camera.
READER = Path(__file__).resolve().with_name("v4l2_reader.py")


def _create_ros_node(capture):
    """Build the rclpy participant, head subscriptions and spin thread.

    Kept separate from ``start_sources`` so a reconnect can rebuild just
    this ROS-facing part without touching the independent UVC/serial
    worker threads owned by ``SourceManager``.
    """
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import (
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu
    from tf2_ros import Buffer, TransformListener

    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("aruco_capture")
    tf = Buffer()
    listener = TransformListener(tf, node)
    config = capture.config
    head = config["head"]

    def stamp(message):
        return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec

    last_vio_received = None

    def vio_sample(message):
        nonlocal last_vio_received
        p, q = message.pose.position, message.pose.orientation
        position, quaternion = [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]
        if (
            not np.isfinite(position + quaternion).all()
            or np.linalg.norm(quaternion) < 1e-8
        ):
            capture.source_state("vio/head", "invalid", "无效 VIO 数值")
            return
        now = time.monotonic()
        if last_vio_received is not None and now - last_vio_received > 2:
            capture.pose.generation += 1
            capture.pose.buffer.clear()
            capture.pose.previous.clear()
        last_vio_received = now
        capture.pose.add_vio(
            PoseSample(stamp(message), np.array(position), np.array(quaternion))
        )
        capture.submit(
            "vio",
            "head",
            stamp(message),
            {"position": position, "quaternion_xyzw": quaternion,
             "frame_id": message.header.frame_id, "pose_frame": head["imu_frame"]},
        )

    def vio(message):
        vio_sample(message)
        # The spin thread takes one message per subscription per wait. When it
        # falls behind (busy process: 25-66 VIO callbacks/s were seen against
        # Insight9's 100 Hz), the rest pile up in the reader and get there late
        # or not at all. Take whatever is already waiting now, so frames that
        # wait for their VIO sample get it a spin cycle earlier.
        subscription = bound.get(head["vio_topic"])
        if subscription is not None:
            try:
                with subscription.handle:
                    for _ in range(100):
                        taken = subscription.handle.take_message(
                            subscription.msg_type, subscription.raw
                        )
                        if taken is None:
                            break
                        vio_sample(taken[0])
            except Exception:
                pass  # e.g. destroyed by a rebind: the next callback carries on
        capture.vio_added()  # wakes frames waiting for these samples

    # CameraInfo comes with every frame (3 x 20 Hz with stereo tracking) and
    # only its stamp changes. Its subscriptions are raw: a message whose bytes
    # after the stamp (the 4-byte CDR encapsulation header, then sec and
    # nanosec) equal the last one is skipped without being deserialised.
    last_info = {}

    def changed_info(key, data):
        """The CameraInfo in `data` if it differs from the last one, else None."""
        body = bytes(data[12:])
        if last_info.get(key) == body:
            return None
        try:
            message = deserialize_message(data, CameraInfo)
        except Exception:
            return None
        last_info[key] = body
        return message

    def info(data):
        message = changed_info("rgb", data)
        if message is None:
            return
        intrinsic = (
            np.array(message.p).reshape(3, 4)[:, :3]
            if head.get("rectified", True)
            else np.array(message.k).reshape(3, 3)
        )
        if not head.get("rectified", True) and np.any(np.abs(message.d) > 1e-8):
            capture.source_state(
                "calibration",
                "invalid",
                "头部输入须为已校正图像；请使用 image_rect_raw",
            )
            return
        if intrinsic[0, 0] > 0 and intrinsic[1, 1] > 0 and np.isfinite(intrinsic).all():
            capture.source_state("calibration", "ready")
            capture.intrinsic = intrinsic
            capture.calibration = {
                "intrinsic": intrinsic.tolist(),
                "width": message.width,
                "height": message.height,
                "frame_id": message.header.frame_id,
            }

    def extrinsic():
        physical = head.get("physical_imu_frame")
        if physical == head["imu_frame"]:
            capture.pose_from_imu = np.asarray(camera_frames.identity())
        elif physical:
            try:
                value = tf.lookup_transform(head["imu_frame"], physical, Time()).transform
                t, q = value.translation, value.rotation
                capture.pose_from_imu = matrix_from_transform([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
            except Exception:
                pass
        try:
            value = tf.lookup_transform(
                head["imu_frame"], head["rgb_frame"], Time()
            ).transform
            t, q = value.translation, value.rotation
            capture.imu_from_rgb = matrix_from_transform(
                [t.x, t.y, t.z], [q.x, q.y, q.z, q.w]
            )
        except Exception:
            pass
        if "left_frame" in head:
            # Stereo tracking: IMU -> left infrared camera, from TF like the RGB
            # one. Looked up in either mode, so a switch to stereo finds it ready.
            try:
                value = tf.lookup_transform(
                    head["imu_frame"], head["left_frame"], Time()
                ).transform
                t, q = value.translation, value.rotation
                capture.imu_from_left = matrix_from_transform(
                    [t.x, t.y, t.z], [q.x, q.y, q.z, q.w]
                )
            except Exception:
                pass

    node.create_timer(1, extrinsic)

    gravity = None
    gravity_samples = 0
    imu_from_frame = {head["imu_frame"]: np.eye(3), "": np.eye(3)}
    imu_topic = head.get("imu_topic", head["vio_topic"].rsplit("/", 1)[0] + "/imu")

    def imu_wanted():
        """The IMU (~340 Hz, by far the busiest topic for the spin thread) is
        only needed for the gravity direction, which capture.start() requires
        when VIO is off. With VIO on it is still taken for its first second, so
        a gravity estimate exists either way, then unsubscribed."""
        return not capture.config.get("vio_enabled", True) or gravity_samples < 300

    def imu(message):
        nonlocal gravity, gravity_samples
        a = message.linear_acceleration
        accel = np.array([a.x, a.y, a.z])
        # At rest the accelerometer reads +1 g pointing up; skip samples
        # dominated by motion.
        if not np.isfinite(accel).all() or abs(np.linalg.norm(accel) - 9.81) > 1.5:
            return
        frame = message.header.frame_id
        if frame not in imu_from_frame:
            try:
                q = tf.lookup_transform(head["imu_frame"], frame, Time()).transform.rotation
            except Exception:
                return
            imu_from_frame[frame] = matrix_from_transform(
                [0, 0, 0], [q.x, q.y, q.z, q.w]
            )[:3, :3]
        accel = imu_from_frame[frame] @ accel
        gravity = accel if gravity is None else 0.98 * gravity + 0.02 * accel
        gravity_samples += 1
        capture.pose.gravity_up = gravity / np.linalg.norm(gravity)

    def image_callback(name, compressed):
        def receive(message):
            capture.submit(
                "image" if compressed else "raw_image",
                name,
                stamp(message),
                bytes(message.data) if compressed else message,
            )

        return receive

    def head_raw(message):
        """Uncompressed head image (head.image_topic without /compressed). Only
        its fields go along: conversion, rotation and JPEG encoding run on the
        capture's head pool, not on this spin thread."""
        capture.submit(
            "image",
            "head",
            stamp(message),
            RawImage(
                message.encoding,
                message.height,
                message.width,
                message.step,
                np.frombuffer(message.data, np.uint8),
            ),
        )

    # ---- Stereo tracking (capture.tracking = "stereo"): the rectified infrared
    # pair and its two CameraInfo, subscribed only while that option is chosen.
    # Callbacks run on the single spin thread, and an exception escaping one
    # would stop rclpy.spin(), so none may raise.
    stereo_infos = {}

    def stereo_info(side):
        def receive(data):
            message = changed_info(side, data)
            if message is None:
                return
            stereo_infos[side] = (list(message.p), message.width, message.height)
            if len(stereo_infos) == 2:
                (left_p, width, height), (right_p, _, _) = (
                    stereo_infos["left"],
                    stereo_infos["right"],
                )
                capture.stereo = stereo_pose.calibration(left_p, right_p, width, height)

        return receive

    pending = {"left": None, "right": None}

    def stereo_image(side):
        """Pair left/right images by stamp (one exposure, within 2 ms) and
        submit each pair once."""
        other = "right" if side == "left" else "left"

        def receive(message):
            if capture.tracking != "stereo":
                return  # switched back to RGB; unsubscribed at the next bind tick
            if message.encoding not in ("mono8", "8UC1"):
                capture.source_state(
                    "stereo/head", "invalid", f"红外图须为 mono8，收到 {message.encoding}"
                )
                return
            try:
                image = (
                    np.frombuffer(message.data, np.uint8)
                    .reshape(message.height, message.step)[:, : message.width]
                    .copy()
                )
            except (TypeError, ValueError):
                capture.source_state("stereo/head", "invalid", "红外图尺寸与数据长度不符")
                return
            current = (stamp(message), image)
            pending[side] = current
            mate = pending[other]
            if mate is not None and abs(mate[0] - current[0]) <= 2_000_000:
                left, right = (current, mate) if side == "left" else (mate, current)
                pending["left"] = pending["right"] = None
                capture.submit("stereo", "head", left[0], (left[1], right[1]))

        return receive

    # Only bind each head subscription once a live publisher is actually
    # visible on the ROS graph — creating it speculatively would sit there
    # silently matching nothing if Insight9 isn't really reachable yet.
    # A compressed head topic (…/compressed) carries JPEG; any other topic is
    # read as an uncompressed sensor_msgs/Image.
    # (topic, type, callback, raw): raw subscriptions get the serialized bytes.
    head_compressed = head["image_topic"].endswith("/compressed")
    head_subscriptions = (
        (head["vio_topic"], PoseStamped, vio, False),
        (head["info_topic"], CameraInfo, info, True),
        (
            head["image_topic"],
            CompressedImage if head_compressed else Image,
            image_callback("head", True) if head_compressed else head_raw,
            False,
        ),
        (imu_topic, Imu, imu, False),
    )
    stereo_subscriptions = ()
    if not capture.stereo_missing():
        stereo_subscriptions = (
            (head["left_info_topic"], CameraInfo, stereo_info("left"), True),
            (head["right_info_topic"], CameraInfo, stereo_info("right"), True),
            (head["left_topic"], Image, stereo_image("left"), False),
            (head["right_topic"], Image, stereo_image("right"), False),
        )
    bound = {}  # topic -> subscription
    # VIO keeps 50 samples (0.5 s at 100 Hz) instead of the sensor-data 5, so a
    # spin thread held up by the busy process catches up instead of losing the
    # samples frames are later looked up against.
    vio_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.BEST_EFFORT
    )

    def bind_head_subscriptions():
        stereo_mode = capture.tracking == "stereo"
        wanted = [
            entry for entry in head_subscriptions if entry[0] != imu_topic or imu_wanted()
        ]
        if stereo_mode:
            wanted += stereo_subscriptions
        else:
            # RGB tracking (also right after switching back from the page): the
            # infrared pair is ~14 MB/s at 20 Hz, so it is not received at all.
            pending["left"] = pending["right"] = None
        # Drop what is no longer wanted: the infrared pair after a switch to RGB
        # tracking, the IMU once VIO provides the head pose.
        keep = {entry[0] for entry in wanted}
        for topic in [topic for topic in bound if topic not in keep]:
            node.destroy_subscription(bound.pop(topic))
        for topic, msg_type, callback, raw in wanted:
            if topic in bound:
                # Once bound, DDS re-matches a publisher that comes and
                # goes on its own; only a missing network interface needs
                # the outer restart, which rebuilds this from scratch.
                continue
            if node.get_publishers_info_by_topic(topic):
                bound[topic] = node.create_subscription(
                    msg_type,
                    topic,
                    callback,
                    vio_qos if topic == head["vio_topic"] else qos_profile_sensor_data,
                    raw=raw,
                )

    node.create_timer(1, bind_head_subscriptions)

    def spin():
        from rclpy.executors import ExternalShutdownException

        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    return node, listener, [thread], image_callback


def start_sources(capture):
    """First-time setup: build the ROS node and start every RGB/serial
    source (UVC, serial, and ROS-topic RGB alike)."""
    node, listener, workers, image_callback = _create_ros_node(capture)
    capture.sources = SourceManager(capture, node, image_callback)
    capture.sources.start()
    return node, listener, workers


class RosLayer:
    """Owns the rclpy participant. rclpy/DDS only scan network interfaces
    once per process (one DDS participant per Context since ROS2 Foxy, not
    per Node), so Insight9's USB link showing up after this process is
    already running is otherwise invisible until the whole rclpy context
    is torn down and rebuilt. UVC/serial worker threads never touch rclpy,
    so they keep running untouched through a restart — only the ROS-topic
    RGB subscriptions (if any) and the head subscriptions get rebuilt."""

    def __init__(self, capture):
        self.capture = capture
        self.node, self.listener, self.workers = start_sources(capture)

    def restart(self):
        import rclpy

        try:
            self.node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()
        for worker in self.workers:
            worker.join(2)
        node, listener, workers, image_callback = _create_ros_node(self.capture)
        self.capture.sources.rebind_node(node, image_callback)
        self.node, self.listener, self.workers = node, listener, workers


def _interface_addresses():
    """{(interface, IPv4)} for every interface that currently has an address.

    DDS can only use an interface that already has an address when the
    participant is created; Insight9's USB NIC appears several seconds before
    it gets its 169.254.x.x address, so names alone are not enough."""
    import fcntl
    import socket
    import struct

    result = set()
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for _, name in socket.if_nameindex():
            try:
                packed = fcntl.ioctl(
                    probe.fileno(),
                    0x8915,  # SIOCGIFADDR
                    struct.pack("256s", name[:15].encode()),
                )
            except OSError:
                continue
            result.add((name, socket.inet_ntoa(packed[20:24])))
    finally:
        probe.close()
    return result


def watch_head_interface(
    capture, layer, stop, interval=1, settle=3, retry=(15, 30, 60)
):
    """While Insight9's head topics are stale, rebuild the rclpy participant
    once the set of addressed network interfaces has changed and stayed
    unchanged for `settle` seconds (its USB link in ROS-native mode). If data
    still doesn't arrive, retry with backoff instead of waiting forever."""
    built = _interface_addresses()
    current, changed_at = built, time.monotonic()
    restarted_at, attempts = None, 0
    while not stop.wait(interval):
        now = time.monotonic()
        try:
            latest = _interface_addresses()
        except OSError:
            continue
        if latest != current:
            current, changed_at = latest, now
        # Image and VIO come from the same Insight9 unit/driver — treat
        # either one going stale as "not fully connected", not just both.
        # Skip the VIO half when it's intentionally disabled (fixed-mount
        # camera, no VIO ever expected).
        stale = now - capture.latest.get("image/head", 0) > 5 or (
            capture.config.get("vio_enabled", True)
            and now - capture.latest.get("vio/head", 0) > 5
        )
        if not stale:
            restarted_at, attempts = None, 0
            continue
        network_changed = current != built and now - changed_at >= settle
        if network_changed:
            attempts = 0
        waited = (
            restarted_at is not None
            and 0 < attempts <= len(retry)
            and now - restarted_at >= retry[attempts - 1]
        )
        if not (network_changed or waited):
            continue
        if not network_changed and attempts == len(retry):
            attempts += 1
            capture.source_state(
                "image/head",
                "disconnected",
                "多次重建 ROS 连接后仍未收到 Insight9 数据，请检查 USB 网线、"
                "ROS_DOMAIN_ID 和话题配置；重新插拔后会自动再试",
            )
            continue
        attempts += 1
        capture.source_state(
            "image/head",
            "connecting",
            f"{'检测到网络变化' if network_changed else '仍未收到 Insight9 数据'}，"
            f"正在重建 ROS 连接（第 {attempts} 次）",
        )
        try:
            layer.restart()
            built, restarted_at = current, time.monotonic()
        except Exception as exc:
            restarted_at = time.monotonic()
            capture.source_state(
                "image/head", "disconnected", f"重新连接失败: {exc}"
            )


def start_ros_layer(capture):
    layer = RosLayer(capture)
    stop = threading.Event()
    watchdog = threading.Thread(
        target=watch_head_interface, args=(capture, layer, stop), daemon=True
    )
    watchdog.start()
    return layer, stop, watchdog


class SourceManager:
    def __init__(self, capture, node=None, image_callback=None):
        self.capture, self.node, self.image_callback = capture, node, image_callback
        self.handles = []

    def scan(self):
        """The page's device list (edge.py asks the board instead)."""
        return scan_devices()

    def _bind_topic(self, item):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage, Image

        stop = threading.Event()
        compressed = item.get("compressed", item["topic"].endswith("/compressed"))
        callback = self.image_callback(item["name"], compressed)

        def receive(message, callback=callback, stop=stop):
            if not stop.is_set():
                callback(message)

        subscription = self.node.create_subscription(
            CompressedImage if compressed else Image,
            item["topic"],
            receive,
            qos_profile_sensor_data,
        )
        self.handles.append((stop, None, subscription))

    def start(self):
        if self.capture.peripherals_released:
            self._mark_released()
            return
        for item in self.capture.config.get("rgb", []):
            if "topic" in item:
                self._bind_topic(item)
            elif "device" in item:
                stop = threading.Event()
                thread = threading.Thread(
                    target=usb_worker, args=(self.capture, item, stop), daemon=True
                )
                self.handles.append((stop, thread, None))
                thread.start()
        for index, item in enumerate(self.capture.config.get("serial", [])):
            stop = threading.Event()
            thread = threading.Thread(
                target=serial_worker,
                args=(self.capture, item, stop, index),
                daemon=True,
            )
            self.handles.append((stop, thread, None))
            thread.start()

    def rebind_node(self, node, image_callback):
        """Reattach ROS-topic RGB subscriptions to a freshly rebuilt node
        after a head reconnect. UVC/serial worker handles are left as-is —
        they never held a reference to the old node."""
        old_node = self.node
        kept = []
        for stop, thread, subscription in self.handles:
            if subscription is not None:
                try:
                    old_node.destroy_subscription(subscription)
                except Exception:
                    pass
            else:
                kept.append((stop, thread, subscription))
        self.handles = kept
        self.node, self.image_callback = node, image_callback
        if self.capture.peripherals_released:
            return
        for item in self.capture.config.get("rgb", []):
            if "topic" in item:
                self._bind_topic(item)

    def close(self):
        for stop, _, _ in self.handles:
            stop.set()
        for _, thread, subscription in self.handles:
            if thread:
                thread.join(4)
                if thread.is_alive():
                    raise ValueError("设备读取尚未退出，请稍后重试")
            if subscription is not None:
                self.node.destroy_subscription(subscription)
        self.handles.clear()

    def _forget_devices(self):
        """Drop what the page shows of the RGB cameras and encoders (not the
        head's): their states, last samples and previews."""
        capture = self.capture
        with capture.lock:
            for key in list(capture.source_states):
                if key not in ("image/head", "vio/head", "stereo/head", "calibration"):
                    capture.source_states.pop(key, None)
            capture.grippers.clear()
            for key in list(capture.latest):
                if key not in ("image/head", "vio/head", "stereo/head"):
                    capture.latest.pop(key, None)
                    capture.arrivals.pop(key, None)
            for key in list(capture.preview):
                if key != "head":
                    capture.preview.pop(key, None)

    def _mark_released(self):
        message = "已释放给其他程序，点“连接外设”重新占用"
        for item in self.capture.config.get("rgb", []):
            self.capture.source_state("image/" + item["name"], "released", message, item.get("device") or item.get("topic"))
        for index, item in enumerate(self.capture.config.get("serial", [])):
            self.capture.source_state(f"serial/{index}", "released", message, item.get("device"))

    def set_connected(self, connected):
        """释放外设 / 连接外设: close every RGB / encoder input so other
        programs can open the cameras and serial ports, or open them again.
        Kept in _devices.json, so a restart does not take them back."""
        capture = self.capture
        with capture.lock:
            if capture.active or capture.draining or capture.reconfiguring:
                raise ValueError("请先停止录制，再释放或连接外设")
            if capture.peripherals_released == (not connected):
                return
            capture.reconfiguring = True
        try:
            if connected:
                capture.peripherals_released = False
                self._forget_devices()
                try:
                    self.start()
                except Exception:
                    self.close()
                    capture.peripherals_released = True
                    self._mark_released()
                    raise
            else:
                # The reader processes and serial ports are closed once
                # close() returns (it raises if a reader has not exited).
                self.close()
                capture.queue.join()
                capture.peripherals_released = True
                self._forget_devices()
                self._mark_released()
            capture.save_devices()
        finally:
            with capture.lock:
                capture.reconfiguring = False

    def apply(self, value):
        capture = self.capture
        with capture.lock:
            if capture.active or capture.draining or capture.reconfiguring:
                raise ValueError("请先停止录制，再选择设备")
            capture.reconfiguring = True
        old = copy.deepcopy(
            {key: capture.config.get(key, []) for key in ("rgb", "serial")}
        )
        try:
            settings = validate_bindings(value, old)
            self.close()
            capture.queue.join()
            with capture.lock:
                capture.config.update(settings)
            self._forget_devices()
            try:
                self.start()
                # With fps, VIO and tracking too, so a device change keeps them.
                capture.save_devices()
                _sync_device_template(capture, settings)
            except Exception:
                self.close()
                capture.config.update(old)
                self.start()
                raise
            return settings
        finally:
            with capture.lock:
                capture.reconfiguring = False


def _sync_device_template(capture, settings):
    """Best-effort: mirror the just-applied rgb/serial device bindings back
    into the on-disk capture.json template (bind-mounted read-write from the
    host), so the next deployment/rebuild already starts from today's working
    by-path/by-id device identities instead of whatever the template shipped
    with. Never lets a write failure (e.g. the host mount is still read-only)
    fail the device switch itself — that already succeeded and is persisted
    separately via _devices.json."""
    try:
        template = json.loads(capture.config_path.read_text())
        template["rgb"] = settings["rgb"]
        template["serial"] = settings["serial"]
        write_json(capture.config_path, template)
    except (OSError, ValueError) as exc:
        print(f"[devices] 无法同步设备绑定到 {capture.config_path}: {exc}")


def local_identity(device, kind):
    """What makes two bindings the same device on this host: the node the
    path resolves to."""
    return os.path.realpath(local_device(device))


def validate_bindings(value, current, available=None, identity=local_identity):
    """Check the page's rgb / serial bindings against `available` (a device
    scan: this host's by default, the board's in edge mode). identity(device,
    kind) tells which bindings name the same device."""
    if not isinstance(value, dict) or set(value) != {"rgb", "serial"}:
        raise ValueError("设备配置须包含 rgb 和 serial")
    if not isinstance(value["rgb"], list) or not isinstance(value["serial"], list):
        raise ValueError("设备配置须为列表")
    if any(not isinstance(x, dict) for key in ("rgb", "serial") for x in value[key]):
        raise ValueError("无效设备配置")
    if {x.get("name") for x in value["rgb"]} != {
        x["name"] for x in current["rgb"]
    } or len(value["rgb"]) != len(current["rgb"]):
        raise ValueError("请保留已配置的 RGB 通道名称")
    if len(value["serial"]) > 2:
        raise ValueError("首版最多配置两个编码器串口")
    result = copy.deepcopy(value)
    used = set()
    assigned_hands = set()
    if available is None:
        available = scan_devices()
    for kind, items in (("video", result["rgb"]), ("serial", result["serial"])):
        for item in items:
            if not isinstance(item, dict):
                raise ValueError("无效设备配置")
            if "device" in item:
                if not valid_device(item["device"], kind):
                    raise ValueError("请选择有效的设备端口")
                item["device"] = next(
                    (
                        x["device"]
                        for x in available[kind]
                        if x["node"] == item["device"]
                    ),
                    item["device"],
                )
                same = identity(item["device"], kind)
                if same in used:
                    raise ValueError("同一个设备不能重复绑定")
                used.add(same)
                if kind == "video":
                    item.pop("topic", None)
                    item.pop("compressed", None)
            elif (
                kind == "video"
                and isinstance(item.get("topic"), str)
                and item["topic"].startswith("/")
            ):
                pass
            else:
                raise ValueError("请选择设备或保留 ROS 话题")
            if kind == "serial":
                baudrate = int(item.get("baudrate", 115200))
                if not 300 <= baudrate <= 4000000:
                    raise ValueError("串口波特率超出范围")
                item["baudrate"] = baudrate
                if item.get("hands", "both") not in ("left", "right", "both"):
                    raise ValueError("请选择参与的编码器通道")
                hands = (
                    {"left", "right"}
                    if item.get("hands", "both") == "both"
                    else {item["hands"]}
                )
                if assigned_hands & hands:
                    raise ValueError(
                        "两个串口须分别选择左手和右手，不能重复绑定编码器通道"
                    )
                assigned_hands.update(hands)
            for key in ("fps", "width", "height"):
                if key in item and not 1 <= int(item[key]) <= (
                    120 if key == "fps" else 8192
                ):
                    raise ValueError("相机分辨率或帧率超出范围")
            if kind == "video":
                if "auto_exposure" in item and not isinstance(item["auto_exposure"], bool):
                    raise ValueError("自动曝光须为 true 或 false")
                if "exposure_time_absolute" in item:
                    value = item["exposure_time_absolute"]
                    if (
                        isinstance(value, bool)
                        or not isinstance(value, (int, float))
                        or value != int(value)
                        or not 1 <= value <= 10000
                    ):
                        raise ValueError(f"{item.get('name', '相机')} 的曝光须为 1–10000 的整数（单位 0.1 ms）")
                    item["exposure_time_absolute"] = int(value)
    return result


def stopped(capture, stop):
    return capture.stop_event.is_set() or stop.is_set()


def stable_path(item, kind):
    value = item["device"]
    value = f"/dev/video{value}" if isinstance(value, int) else value
    if "/by-" not in value:
        value = next(
            (x["device"] for x in scan_devices()[kind] if x["node"] == value), value
        )
    return value


def usb_worker(capture, item, stop=None):
    stop = stop or capture.stop_event
    key = "image/" + item["name"]
    device = stable_path(item, "video") # 转换成稳定的设备路径，使用by-path（推荐）或by-id，避免/dev/videoX变化导致的设备切换

    while not stopped(capture, stop):
        process = None
        # Reader stderr goes to a file, read only when it exits: a pipe that
        # is never drained could fill up and stall the reader.
        errors = tempfile.TemporaryFile()
        try:
            capture.source_state(key, "connecting", "等待相机，自动重连中", device)
            path = local_device(device) # 转换到docker容器内的设备路径
            if not os.path.exists(path):
                raise OSError("相机未连接")
            # A child process bounds V4L2 driver stalls as well as unplug
            # failures. It passes the camera's own JPEG through untouched and
            # stamps each frame with the V4L2 kernel capture time, so the
            # recorded time no longer includes decode/re-encode/pipe delays.
            # It also sets the frame rate and, with auto_exposure false, the
            # manual exposure (exposure_dynamic_framerate=0 keeps the
            # configured fps: when it is on, the camera may stretch frame
            # intervals to fit the exposure).
            process = subprocess.Popen(
                [sys.executable, str(READER), path, *reader_args(item)],
                stdout=subprocess.PIPE,
                stderr=errors,
                cwd=PACKAGE_ROOT,
            )
            data = bytearray()
            last_frame = time.monotonic()
            while not stopped(capture, stop):
                if time.monotonic() - last_frame > 4:
                    raise OSError("相机 4 秒无图像，请检查设备占用或采集格式")
                ready, _, _ = select.select([process.stdout], [], [], 0.2)
                if not ready:
                    continue
                chunk = os.read(process.stdout.fileno(), 1 << 20)
                if not chunk:
                    try:
                        process.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        pass
                    errors.seek(0)
                    reason = errors.read().decode(errors="replace").strip()
                    raise OSError(
                        reason.splitlines()[-1]
                        if reason
                        else "相机断开或无法读取，请检查权限、占用和采集格式"
                    )
                data.extend(chunk)
                if len(data) > 32 * 1024 * 1024:
                    raise ValueError("相机图像超过缓冲上限")
                while len(data) >= FRAME_HEADER.size:
                    stamp_ns, size = FRAME_HEADER.unpack_from(data)
                    if len(data) < FRAME_HEADER.size + size:
                        break
                    jpeg = bytes(data[FRAME_HEADER.size : FRAME_HEADER.size + size])
                    del data[: FRAME_HEADER.size + size]
                    if not stopped(capture, stop):
                        last_frame = time.monotonic()
                        capture.source_state(key, "ready", "", device)
                        # The kernel capture time doubles as the sample time,
                        # so RGB rows are aligned on when the frame was taken.
                        capture.submit(
                            "image", item["name"], stamp_ns, jpeg, stamp_ns / 1e9
                        )
        except (OSError, ValueError) as exc:
            if not stopped(capture, stop):
                capture.source_state(key, "disconnected", str(exc), device)
        finally:
            if process:
                process.terminate()
                try:
                    process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1)
                process.stdout.close()
            errors.close()
        stop.wait(1)


def handle_serial_line(capture, item, index, line, device, stop=None, received=None):
    """One line from encoder serial port `index` (configured as `item`), parsed
    by encoder_line (the board's recorder parses it the same way): info / error
    lines go to the page's serial log, calibration-mode angle readings to
    capture.serial_angle, widths to capture.submit("gripper", ...). Used by
    serial_worker below and by edge.py for the lines the RDK X5 board forwards
    (`received`: when the board read the line, on this host's clock; None
    means now)."""
    key = f"serial/{index}"
    try:
        kind, value = encoder_line.parse(item, line)
    except encoder_line.ERRORS as exc:
        capture.source_state(key, "invalid", "串口格式错误: " + str(exc), device)
        return
    if kind == "info":
        capture.log_serial(index, value)
    elif kind == "error":
        if value["error"] != "read error":
            capture.log_serial(index, value)
        capture.source_state(
            key, "invalid", "编码器上报: " + str(value["error"]), device
        )
    elif kind == "angle":
        capture.serial_angle[index] = {**value, "t": time.monotonic()}
        capture.source_state(key, "invalid", "标定模式：等待记录标定点", device)
    else:
        if not capture.stop_event.is_set() and not (stop and stop.is_set()):
            for arm, sample in value:
                capture.submit("gripper", arm, 0, sample, received)
        valid = all(sample["valid"] for _, sample in value)
        capture.source_state(
            key,
            "ready" if valid else "invalid",
            "" if valid else "开合度超出标定范围",
            device,
        )


def serial_worker(capture, item, stop=None, index=0):
    import serial

    stop = stop or capture.stop_event
    key = f"serial/{index}"
    device = stable_path(item, "serial")
    while not stopped(capture, stop):
        if "/by-" not in device:
            device = stable_path({"device": device}, "serial")
        try:
            capture.source_state(key, "connecting", "等待编码器，自动重连中", device)
            with serial.Serial(
                local_device(device),
                item.get("baudrate", 115200),
                timeout=0.2,
                exclusive=True,
            ) as port:
                with capture.serial_lock:
                    capture.serial_ports[index] = port
                try:
                    data = bytearray()
                    last_data = time.monotonic()
                    while not stopped(capture, stop):
                        raw = port.read(max(1, min(port.in_waiting, 4096)))
                        if not raw:
                            if time.monotonic() - last_data > 4:
                                raise OSError("串口 4 秒无数据，正在重新连接")
                            continue
                        last_data = time.monotonic()
                        data.extend(raw)
                        if len(data) > 4096:
                            data.clear()
                            capture.source_state(
                                key, "invalid", "串口单行超过 4096 字节", device
                            )
                        while b"\n" in data:
                            line, _, rest = data.partition(b"\n")
                            data = bytearray(rest)
                            line = line.strip()
                            if line:
                                handle_serial_line(capture, item, index, line, device, stop)
                finally:
                    with capture.serial_lock:
                        capture.serial_ports.pop(index, None)
        except (OSError, ValueError, serial.SerialException) as exc:
            if not stopped(capture, stop):
                capture.source_state(key, "disconnected", str(exc), device)
        stop.wait(1)
