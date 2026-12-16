"""Replay VIO lifecycle events through the actual ROS mapper in its runtime image."""
from collections import deque
from functools import partial
import json
import threading
from types import SimpleNamespace as S

import cv2
import numpy as np
import pytest
pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import Buffer
from sensor_msgs.msg import CameraInfo, CompressedImage

from insight_capture.runtime.diagnostics import DiagnosticEvents
from insight_capture.runtime.mapping.looper_node import CameraState, LooperNode, wrist_view
from insight_capture.runtime.mapping.rig import LatestViewQueue
from insight_capture.runtime.mapping.superglue_backend import InferenceUnavailable
from insight_capture.runtime.mapping.synchronization import StereoPairSynchronizer
from insight_capture.runtime.mapping.wrist_motion import Drift, WristMotion
from insight_capture.runtime.uvc_bridge import mapping_frames

RESET_STATES = ["NOT_INITED", "NO_CALIBRATION", "RESTARTING", "STOPPED"]

class Sink:
    def __init__(self):
        self.values = []
    def publish(self, value):
        self.values.append(value)
    def sendTransform(self, value):
        pass

def message(seconds, x=0.):
    value = PoseStamped()
    value.header.stamp.sec = seconds
    value.pose.position.x = x
    value.pose.orientation.w = 1.
    return value


@pytest.mark.parametrize("optical_axes", [True, False])
def test_head_uses_published_vio_axes_and_preserves_stereo_baseline(mapper, optical_axes):
    imu = "head_camera_imu"
    mapper.inputs = {"head": {"imu_frame": imu, "center_left_frame": "left", "center_right_frame": "right"}}
    mapper.tf_buffer = Buffer()
    parent = imu
    if optical_axes:
        body = TransformStamped(child_frame_id=imu + "_optical")
        body.header.frame_id = imu
        body.transform.rotation.z = 1.
        mapper.tf_buffer.set_transform_static(body, "test")
        parent = body.child_frame_id
    infos = []
    for i, side in enumerate(("left", "right")):
        edge = TransformStamped(child_frame_id=side)
        edge.header.frame_id = parent
        edge.transform.translation.x = -.05 + i * .07
        edge.transform.rotation.w = 1.
        mapper.tf_buffer.set_transform_static(edge, "test")
        info = CameraInfo(width=640, height=480, r=np.eye(3).ravel().tolist(),
                          p=[500., 0., 320., -35. * i, 0., 500., 240., 0., 0., 0., 1., 0.])
        info.header.frame_id = side
        infos.append(info)
    assert mapper.configure("head", infos)
    models = mapper.backend_calls[-1][1]["cameras"]
    for i, model in enumerate(models):
        expected = np.eye(4)
        expected[0, 3] = -.05 + i * .07
        np.testing.assert_allclose(model["imu_from_camera"], expected, atol=1e-9)
    assert mapper.cameras["head"].center[0, 3] == pytest.approx(-.015)


@pytest.mark.parametrize("right", [True, {"topic": "/right"}, {"topic": "invalid topic", "camera_info_topic": "/info"},
                                   {"topic": "/left", "camera_info_topic": "/info"}])
def test_bad_optional_wrist_input_does_not_stop_mapper(mapper, right):
    mapper.inputs = {"wrist": {"left_image_topic": "/left"}}
    mapper.subscribe_wrist_motion("wrist", right)
    assert mapper.cameras["wrist"].motion is None


def test_stereo_checks_keep_up_when_map_is_busy_and_ignore_old_work(mapper, tmp_path):
    state = mapper.cameras["wrist"]
    state.tracking = "TRACKING_STATIC"
    state.model, state.info = {}, S()
    state.motion = WristMotion()
    state.motion.info = S()
    mapper.runtime_config = tmp_path / "runtime.json"
    mapper.runtime_config.write_text('{"localization": {}}')
    mapper.stats["localization_ready"] = False
    mapper.motion_work = LatestViewQueue(mapper.names)
    for i in range(1, 26):
        msg = message(10, 2. + i * .05)
        msg.header.stamp.nanosec = round(i * 1e9 / 30)
        mapper.on_image("wrist", 0, msg)
        mapper.on_image("wrist", 1, msg)
        mapper.on_frame_pose("wrist", msg.header, msg.pose)
    assert len(mapper.work.pending) == len(mapper.motion_work.pending) == 1
    item = mapper.motion_work.get_nowait()
    (a, start), (b, end), info = item.window
    assert end.stamp_ns >= 10_600_000_000
    assert 200_000_000 <= end.stamp_ns - start.stamp_ns <= 400_000_000
    assert state.odometry.drift is None
    drift = Drift(start.stamp_ns, end.stamp_ns, np.array([1.5, 0., 0.]), .01, 36)
    state.motion.check = lambda *args: drift
    mapper.check_wrist_motion(item)
    assert state.odometry.drift is drift
    assert len(state.motion.excess) == 1
    mapper.on_input_reconnect()
    mapper.check_wrist_motion(item)
    assert state.odometry.drift is None
    assert not state.motion.excess
    assert state.reference_count == 0


def test_wrist_view_rejects_invalid_geometry_without_blocking_capture():
    warnings = []
    logger = S(warning=warnings.append)
    settings = wrist_view(dict(name="a", wrist_focal_scale=True, wrist_view_pitch_deg=np.nan), logger)
    assert settings == {"focal_scale": .95, "view_pitch_deg": 25.}
    assert len(warnings) == 2
    assert wrist_view(dict(name="b", wrist_focal_scale=1, wrist_view_pitch_deg=0), logger) == {
        "focal_scale": 1, "view_pitch_deg": 0}
    assert len(warnings) == 2


def test_insight1_jpeg_and_same_exposure_vio_localize_each_wrist(mapper, tmp_path):
    mapper.names = ("head", "insight1_a", "insight1_b")
    wrists = mapper.names[1:]
    mapper.inputs = {name: {"fisheye_jpeg": True, "imu_frame": name + "_camera_imu",
                            "center_left_frame": name + "_camera_left",
                            "center_right_frame": name + "_camera_right"} for name in wrists}
    mapper.inputs[wrists[1]].update(focal_scale=1., view_pitch_deg=0.)
    mapper.cameras = {"head": mapper.cameras["head"],
                      **{name: CameraState(tracking="TRACKING") for name in wrists}}
    mapper.status_publishers.update({name: Sink() for name in wrists})
    mapper.pose_publishers.update({name: Sink() for name in wrists})
    mapper.frames.update({name: name + "_global" for name in wrists})
    mapper.work, mapper.prepared = LatestViewQueue(mapper.names), LatestViewQueue(mapper.names)
    mapper.stop = threading.Event()
    mapper.head_image_size = (48, 64)
    mapper.runtime_config = tmp_path / "runtime.json"
    mapper.runtime_config.write_text('{"localization": {}}')
    mapper.tf_buffer = Buffer()
    mapper.right_info = None
    mapper.features = S(extract=lambda gray: S(keypoints=np.empty((0, 2)), descriptors=np.empty((0, 256))))

    for name in wrists:
        # The IMU origin differs from the optical frame on Insight1. VIO
        # reports optical axes and the physical IMU position.
        left = TransformStamped(child_frame_id=name + "_camera_left")
        left.header.frame_id = name + "_camera_imu"
        left.transform.rotation.z = left.transform.rotation.w = 2. ** -.5
        left.transform.translation.y = .02
        right = TransformStamped(child_frame_id=name + "_camera_right")
        right.header.frame_id = left.child_frame_id
        right.transform.rotation.w = 1.
        right.transform.translation.x = .04
        optical = TransformStamped(child_frame_id=name + "_camera_imu_optical")
        optical.header.frame_id = left.child_frame_id
        optical.transform.rotation.w = 1.
        for edge in (left, right, optical):
            mapper.tf_buffer.set_transform_static(edge, "test")

    def request(command, **metadata):
        mapper.backend_calls.append((command, metadata))
        if command == "localize":
            result = np.array(metadata["odom_from_imu"])
            result[1, 3] = 1.
            return {"localized": True, "verified_relocalization": True, "map_revision": 12,
                    "map_from_imu": result.tolist(), "inliers": 22, "mutual_reprojection": True}

    mapper.backend.request = request
    jpeg = cv2.imencode(".jpg", np.zeros((48, 64), np.uint8))[1].tobytes()
    for index, name in enumerate(wrists):
        state = mapper.cameras[name]
        # One wrist has no right image. The other only has a stale one.
        callbacks = {}
        mapper.inputs[name]["left_image_topic"] = f"/{name}/left"
        mapper.camera_inputs = S(create_subscription=lambda typ, topic, cb, qos: callbacks.update({typ: cb}))
        mapper.subscribe_wrist_motion(name, {"camera_info_topic": f"/{name}/info", "topic": f"/{name}/right"})
        state.clock.offset_ns, state.clock.samples = 0, 100
        info = state.info = CameraInfo(width=64, height=48, distortion_model="equidistant",
                                      k=[22., 0., 32., 0., 22., 24., 0., 0., 1.],
                                      d=[-.04, 0., 0., 0.])
        info.header.frame_id = name + "_camera_left"
        frame_pose = message(10, x=index + 1.)
        mapper.on_frame_pose(name, frame_pose.header, frame_pose.pose)
        image = CompressedImage(header=frame_pose.header, format="jpeg", data=jpeg)
        image.header.frame_id = info.header.frame_id
        if index:
            callbacks[CameraInfo](info)
            callbacks[CompressedImage](CompressedImage(header=message(9).header, format="jpeg", data=jpeg))
            assert not mapper.work.pending
        mapper.on_image(name, 0, image)
        assert not state.motion.pairs
        mapper.prepare(mapper.work.get_nowait())
        mapper.process(mapper.prepared.get_nowait())
        np.testing.assert_allclose(state.center[:3, 3], [.04, 0., 0.], atol=1e-9)
        assert state.reference_anchors[-1][1]["mutual_reprojection"]
        np.testing.assert_allclose(state.center[:3, :3], np.eye(3), atol=1e-9)

    assert [command for command, _ in mapper.backend_calls] == ["camera", "localize", "accept"] * 2
    registered = [args for command, args in mapper.backend_calls if command == "camera"]
    assert [args["camera_id"] for args in registered] == [2, 3]
    assert registered[0]["camera"]["intrinsics"] == pytest.approx([24 * .95, 24 * .95, 23.5, 31.5])
    assert registered[1]["camera"]["intrinsics"] == pytest.approx([24., 24., 23.5, 31.5])
    for args, pitch in zip(registered, [25., 0.]):
        extrinsic = np.asarray(args["camera"]["imu_from_camera"])
        np.testing.assert_allclose(extrinsic[:3, 3], [.02, 0., 0.], atol=1e-9)
        expected = cv2.Rodrigues(np.array([np.deg2rad(pitch), 0., 0.]))[0]
        np.testing.assert_allclose(extrinsic[:3, :3], expected, atol=1e-9)
        physical = np.array(args["camera"]["imu_from_left"])
        np.testing.assert_allclose(physical[:3, :3], np.eye(3), atol=1e-9)
    queries = [args for command, args in mapper.backend_calls if command == "localize"]
    assert all(args["search_budget_ms"] == 250 and args["reference_offset"] == 0 for args in queries)
    assert all("verification_budget_ms" not in args for args in queries)
    assert all(args["verify_reprojection"] and args["descriptor_precheck"] for args in queries)
    assert [args["odom_from_imu"][0][3] for args in queries] == [1., 2.]
    assert all(args["images"][0].shape == (64, 48) and args["stamp_ns"] == 10**10 for args in queries)
    mapper.now += 40_000_000
    for index, name in enumerate(mapper.names):
        frame_pose = message(10, x=float(index))
        frame_pose.header.stamp.nanosec = 40_000_000
        mapper.on_frame_pose(name, frame_pose.header, frame_pose.pose)
    mapper.publish_poses()
    mapper.publish_status()
    for name in wrists:
        assert mapper.pose_publishers[name].values[-1].header.frame_id == "insight9_map"
        assert json.loads(mapper.status_publishers[name].values[-1].data)["localized"]


def test_two_uvc_wrists_query_the_live_head_map_at_their_exposure_stamps(mapper, tmp_path):
    from array import array
    from sensor_msgs.msg import CompressedImage

    mapper.names = ("head", "uvc_left", "uvc_right")
    mapper.cameras = {"head": mapper.cameras["head"], "uvc_left": CameraState(mono=True),
                      "uvc_right": CameraState(mono=True)}
    mapper.work, mapper.prepared = LatestViewQueue(mapper.names), LatestViewQueue(mapper.names)
    mapper.frames.update({name: name + "_global" for name in mapper.names[1:]})
    mapper.pose_publishers.update({name: Sink() for name in mapper.names[1:]})
    mapper.status_publishers.update({name: Sink() for name in mapper.names[1:]})
    mapper.head_image_size = (48, 64)
    mapper.features = S(extract=lambda gray: S(keypoints=np.empty((0, 2)), descriptors=np.empty((0, 256))))
    devices = [{"product": "1bcf:28c4", "serial": role, "port": str(index)}
               for index, role in enumerate(("left", "right"))]
    entries = []
    for index, device in enumerate(devices):
        path = tmp_path / f"{device['serial']}.json"
        path.write_text(json.dumps({"camera_calibrations": [{"intrinsics": {
            "camera_model": "FISHEYE", "width": 64, "height": 48, "fx": 25 + index,
            "fy": 27, "cx": 32, "cy": 24, "distortion_coef": [0., 0., 0., 0.],
        }}]}))
        entries.append({"product": device["product"], "serial": device["serial"],
                        "calibration": path.name, "rotation_deg": 180 * index})
    (tmp_path / "uvc-localization.json").write_text(json.dumps(entries))

    result_pose = np.eye(4)
    result_pose[0, 3] = 2.
    verified = True

    def request(command, **metadata):
        mapper.backend_calls.append((command, metadata))
        if command == "localize":
            return {"localized": True, "verified_relocalization": verified, "map_revision": 12,
                    "map_from_imu": result_pose.tolist(), "inliers": 22}

    mapper.backend.request = request
    jpeg = cv2.imencode(".jpg", np.zeros((48, 64), np.uint8))[1]

    def push(device, elapsed=0):
        role = device["serial"]
        name = "uvc_" + role
        infos, frames = Sink(), Sink()
        publish = mapping_frames(mapper, tmp_path, role, device, devices, (infos, frames))
        value = CompressedImage(format="jpeg", data=array("B", jpeg.tobytes()))
        value.header.frame_id = name + "_optical"
        value.header.stamp.sec, value.header.stamp.nanosec = divmod(mapper.now - elapsed, 10**9)
        publish(value)
        publish(value)
        assert value.header.frame_id == name + "_optical"
        assert len(infos.values) == len(frames.values) == 1
        mapper.on_mono_info(name, infos.values[0])
        mapper.on_mono_image(name, frames.values[0])
        return mapper.work.get_nowait()

    left, right = push(devices[0]), push(devices[1], 80_000_000)
    mapper.stats.update(state="building", localization_ready=False)
    mapper.prepare(left)
    assert mapper.cameras[left.view].diagnostics["reason"] == "map_not_ready"
    assert not mapper.backend_calls
    mapper.stats.update(state="mapping", localization_ready=True)
    for item in (left, right):
        mapper.prepare(item)
        mapper.process(mapper.prepared.get_nowait())
    assert [command for command, _ in mapper.backend_calls] == ["camera", "localize", "accept"] * 2
    requests = [params for command, params in mapper.backend_calls if command == "localize"]
    assert [params["camera_id"] for params in requests] == [2, 3]
    assert all(0 < params["verification_budget_ms"] <= 1000 for params in requests)
    assert all(not params.get("verify_reprojection") for params in requests)
    assert all(not params.get("descriptor_precheck") for params in requests)
    assert all(params["images"][0].shape == (64, 48) for params in requests)
    for item in (left, right):
        pose, = mapper.pose_publishers[item.view].values
        assert pose.header.frame_id == "insight9_map"
        assert pose.header.stamp.sec * 10**9 + pose.header.stamp.nanosec == item.stamp_ns
        assert pose.pose.position.x == 2.
    assert abs(mapper.pose_publishers[right.view].values[0].pose.orientation.z) == pytest.approx(1.)

    # A new attachment invalidates work and poses from the previous attachment.
    replacement = push(devices[1])
    mapper.process(right)
    assert len(mapper.pose_publishers[right.view].values) == 1
    verified = False
    mapper.prepare(replacement)
    mapper.process(mapper.prepared.get_nowait())
    assert len(mapper.pose_publishers[right.view].values) == 1
    mapper.publish_status()
    assert json.loads(mapper.status_publishers[left.view].values[-1].data)["tracking_mode"] == "map_match"
    right_status = json.loads(mapper.status_publishers[right.view].values[-1].data)
    assert not right_status["localized"]
    assert right_status["reason"] == "unverified_relocalization"
    mapper.reset_map(None, None)
    mapper.publish_status()
    assert not json.loads(mapper.status_publishers[left.view].values[-1].data)["localized"]

@pytest.fixture
def mapper():
    node = object.__new__(LooperNode)
    node.lock, node.processing = threading.RLock(), threading.Lock()
    node.head, node.names = "head", ("head", "wrist")
    node.cameras = {name: CameraState() for name in node.names}
    node.ready, node.generation, node.session_id = True, 0, "fixture"
    node.now = node.last_map_source_ns = 10_000_000_000
    node.last_reset_wall_ns, node.last_geometry = 0, 0.
    node.last_reset_reason, node.last_reconnect_wall_ns = "startup", 0
    node.input_generation = 0
    node.map_times = deque(maxlen=32)
    node.last_pose_tick, node.head_raw_correction = None, np.eye(4)
    node.pose_corrections = deque(maxlen=1000)
    node.work, node.prepared = LatestViewQueue(node.names), LatestViewQueue(node.names)
    node.sync = StereoPairSynchronizer(tolerance_ns=2_000_000)
    node.frames = {name: name + "_global" for name in node.names}
    node.pose_publishers = {name: Sink() for name in node.names}
    node.status_publishers = {name: Sink() for name in node.names}
    node.tf_broadcaster = Sink()
    node.feature_publisher, node.reference_points, node.reference_image = Sink(), Sink(), Sink()
    node.backend_calls = []
    node.backend = S(request=lambda *a, **k: node.backend_calls.append((a, k)))
    node.stats = {"state": "mapping", "map_point_count": 20, "localization_ready": True}
    node.get_clock = lambda: S(now=lambda: S(nanoseconds=node.now))
    logger = S(info=lambda *a: None, warning=lambda *a: None, error=lambda *a: None)
    node.get_logger = lambda: logger
    node.events = DiagnosticEvents(logger)
    for name, state in node.cameras.items():
        state.center, state.geometry_id = np.eye(4), ("unchanged_geometry",)
        state.tracking = "TRACKING"
        state.clock.offset_ns, state.clock.samples = 0, 100
        state.last_raw_source_ns = state.last_raw_received_ns = node.now
        value = message(10, 2. if name == "wrist" else 0.)
        node.on_frame_pose(name, value.header, value.pose)
        correction, native = np.eye(4), np.eye(4)
        correction[0, 3] = 10. if name == "wrist" else 0.
        native[0, 3] = value.pose.position.x
        # The initialized alignment predates the first image used by each test.
        state.fusion.observe(correction, native, node.now, node.now - 100_000_000, verified=True)
        state.correction = state.fusion.emitted.copy()
    node.publish_poses()
    assert [p.pose.position.x for p in node.pose_publishers["wrist"].values] == [12.]
    for sink in node.pose_publishers.values():
        sink.values.clear()
    return node

def advance(node, *, wrist_x=0., seconds=21):
    # The wall/source clocks remain continuous across the SDK restart.
    for index in range(100):
        node.now = (seconds - 1) * 1_000_000_000 + index * 10_000_000
        for name in node.names:
            value = message(0)
            value.header.stamp.sec, value.header.stamp.nanosec = divmod(node.now, 1_000_000_000)
            node.on_vio(name, value)
    node.now = seconds * 1_000_000_000
    for name in node.names:
        value = message(seconds, wrist_x if name == "wrist" else 0.)
        node.on_vio(name, value)
        node.on_frame_pose(name, value.header, value.pose)

def publish_frame(node, wrist_x=2.):
    node.now += 100_000_000
    for name in node.names:
        value = message(0, wrist_x if name == "wrist" else 0.)
        value.header.stamp.sec, value.header.stamp.nanosec = divmod(node.now, 1_000_000_000)
        node.on_frame_pose(name, value.header, value.pose)
    node.publish_poses()


def wrist_match(node, correction, *, stamp=None, verified=False):
    state = node.cameras["wrist"]
    odom = np.eye(4)
    odom[0, 3] = state.buffer.lookup(state.latest_source_ns if stamp is None else stamp).translation[0]
    matched_pose = odom.copy()
    matched_pose[0, 3] += correction
    item = S(view="wrist", generation=node.generation, input_generation=node.input_generation,
             tracking_epoch=state.tracking_epoch,
             stamp_ns=node.now if stamp is None else stamp)
    return node.commit_result(item, {
        "localized": True, "map_from_imu": matched_pose, "verified_relocalization": verified,
        "map_revision": 2, "matches": 22, "inliers": 16, "grid_cells": 5,
        "reprojection_rms_px": .8, "gripper_mask_height_ratio": 0.,
    }, odom)


def test_tracking_without_static_flag_rejects_an_isolated_dual_reference_jump(mapper):
    wrist = mapper.cameras["wrist"]
    for _ in range(12):
        publish_frame(mapper)
    assert wrist.tracking == "TRACKING" and wrist.stationary_correction is None
    wrist.track_until_ns = mapper.now + 1_000_000_000
    assert not wrist_match(mapper, 10.065, verified=True)
    first = mapper.now
    assert wrist.diagnostics["reason"] == "awaiting_confirmation"
    assert wrist.track_until_ns == 0
    assert not wrist.diagnostics["confirmed"] and wrist.reference_count == 0
    # Reusing an exposure or refitting the previous observation is not
    # independent temporal evidence.
    assert not wrist_match(mapper, 10.066, stamp=first, verified=True)
    for _ in range(5):
        publish_frame(mapper)
    assert wrist_match(mapper, 10.001, verified=True)
    assert wrist.reference_count == 1 and wrist.fusion.pending is None
    for _ in range(5):
        publish_frame(mapper)
    assert max(abs(p.pose.position.x - 12.) for p in mapper.pose_publishers["wrist"].values) < .0001
    assert not wrist_match(mapper, 10.065, verified=True)
    publish_frame(mapper)
    assert wrist_match(mapper, 10.062, verified=True)
    assert wrist.reference_count == 2
    assert wrist.fusion.diagnostics["mode"] == "ekf"
    assert 10. < wrist.fusion.posterior[0, 3] < 10.0001
    for _ in range(6):
        publish_frame(mapper)
    assert max(abs(p.pose.position.x - 12.) for p in mapper.pose_publishers["wrist"].values) < .0001


def test_quiet_tracking_still_passes_through_native_motion_and_updates_alignment(mapper):
    wrist = mapper.cameras["wrist"]
    for i in range(80):
        publish_frame(mapper, wrist_x=2. + (i % 2) * .0001)
        if i % 10 == 0:
            assert wrist_match(mapper, 10. + (.008 if i % 20 == 0 else -.008), verified=True)
    assert wrist.reference_count == 8
    poses = [p.pose.position.x for p in mapper.pose_publishers["wrist"].values]
    assert .0001 < np.ptp(poses) < .0005
    assert wrist.stationary_correction is None and wrist.tracking == "TRACKING"
    # No dwell or speed limit on the native pose when the user moves.
    publish_frame(mapper, wrist_x=2.0301)
    assert mapper.pose_publishers["wrist"].values[-1].pose.position.x - poses[-1] == pytest.approx(.03, abs=.0001)
    assert wrist_match(mapper, 10.065, verified=True)
    assert wrist.fusion.diagnostics["mode"] == "relocalizing"


@pytest.mark.parametrize("held", [True, False])
@pytest.mark.parametrize("window,lag,cut,recovery", [(7, 5, .28, .28), (6, 7, 0., .48)])
def test_only_the_remaining_stereo_supported_rollback_is_applied(mapper, tmp_path, held, window, lag, cut, recovery):
    wrist = mapper.cameras["wrist"]
    initial_source = wrist.fusion.source_ns
    wrist.motion = WristMotion()
    mapper.runtime_config = tmp_path / "runtime.json"
    mapper.runtime_config.write_text('{"localization": {}}')
    if held:
        mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    start = mapper.now
    item = S(view="wrist", generation=0, input_generation=0, tracking_epoch=0,
             window=None, left=None, model=None)

    def step(i, x):
        mapper.now = start + round(i * 1e9 / 30)
        for name in mapper.names:
            value = message(0, x if name == "wrist" else 0.)
            value.header.stamp.sec, value.header.stamp.nanosec = divmod(mapper.now, 1_000_000_000)
            mapper.on_frame_pose(name, value.header, value.pose)
        mapper.publish_poses()

    # 76 cm of SDK travel. A late pair of results still describes the
    # past, but must never change the current velocity.
    for i in range(1, 20):
        step(i, 2. + .04 * i)
        if i - lag in (window, 2 * window):
            first, last = i - lag - window, i - lag
            check = Drift(start + round(first * 1e9 / 30), start + round(last * 1e9 / 30),
                          np.array([1.2, 0., 0.]), 0., 55)
            wrist.motion.check = lambda *args: check
            mapper.check_wrist_motion(item)
    assert wrist.odometry.suppressed_m == pytest.approx(cut)
    assert (wrist.stationary_correction is not None) == held
    # End the gesture before the rollback, so a one-frame velocity
    # extrapolation cannot be confused with a stereo adjustment.
    step(20, 2.76)
    # The SDK now takes back 56 cm. Only recover supported remaining travel.
    step(21, 2.20)
    assert wrist.resume_after_ns == mapper.now and wrist.stationary_correction is None
    assert wrist.fusion.diagnostics["recovery_mm"] == pytest.approx(1000 * recovery)
    assert not wrist.diagnostics["confirmed"] and wrist.reference_count == 0
    assert wrist.fusion.source_ns == initial_source
    for i in range(22, 165):
        step(i, 2.20)
    poses = [m.pose.position.x for m in mapper.pose_publishers["wrist"].values]
    assert max(poses) == pytest.approx(12.76 - cut)
    assert np.min(np.diff(poses)) >= -.005001
    assert poses[-1] == pytest.approx(12.76 - cut - recovery, abs=1e-5)
    assert not wrist.motion.excess


def test_sdk_translation_revision_reopens_static_wrist_for_a_fresh_exposure(mapper):
    wrist = mapper.cameras["wrist"]
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    assert wrist.stationary_correction is not None
    publish_frame(mapper, wrist_x=5.)
    jump = mapper.now
    assert wrist.odometry.revisions == 1
    assert wrist.resume_after_ns == jump
    assert not wrist_match(mapper, 10., stamp=jump)
    publish_frame(mapper, wrist_x=5.01)
    assert mapper.pose_publishers["wrist"].values[-1].pose.position.x == pytest.approx(12.01)
    assert not wrist_match(mapper, 10.2)
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["wrist"].values[-1].data)
    assert status["geometric_match"] and not status["confirmed"]
    assert status["reason"] == "awaiting_relocalization"
    assert status["waiting_for_fresh_match"]
    assert wrist_match(mapper, 10.2, verified=True)
    assert wrist.resume_after_ns is None


def test_motion_cannot_refreeze_or_erase_an_accepted_large_correction(mapper):
    wrist = mapper.cameras["wrist"]
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    mapper.on_tracking("wrist", "TRACKING")
    publish_frame(mapper)
    assert wrist_match(mapper, 10.3, verified=True)
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["wrist"].values[-1].data)
    assert status["confirmed"] and status["tracking_mode"] == "vio_only"
    assert status["fusion"]["injection_remaining_mm"] == pytest.approx(300.)
    assert status["fusion"]["correcting"]
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    mapper.on_tracking("wrist", "TRACKING")
    assert wrist.stationary_correction is None
    publish_frame(mapper)
    assert not wrist_match(mapper, 12.)
    assert wrist.fusion.posterior[0, 3] == pytest.approx(10.3)
    for _ in range(30):
        publish_frame(mapper)
    poses = mapper.pose_publishers["wrist"].values
    x = np.array([p.pose.position.x for p in poses])
    ts = np.array([p.header.stamp.sec + p.header.stamp.nanosec * 1e-9 for p in poses])
    assert np.all(np.diff(x) >= -1e-9)
    assert np.all(np.diff(x) <= .15 * np.diff(ts) + 1e-9)
    assert x[-1] == pytest.approx(12.3, abs=.0001)
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["wrist"].values[-1].data)
    assert not status["fusion"]["correcting"]
    assert status["waiting_for_fresh_match"]


def test_stale_frame_pose_can_be_distinguished_from_live_matching_failure(mapper):
    mapper.now += 2_000_000_001
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["wrist"].values[-1].data)
    assert status["tracking_status"] == "TRACKING"
    assert not status["frame_pose_fresh"] and not status["localized"]
    fresh = message(12, 2.)
    mapper.on_frame_pose("wrist", fresh.header, fresh.pose)
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["wrist"].values[-1].data)
    assert status["frame_pose_fresh"] and status["localized"]


def test_wrist_status_reports_prediction_while_common_pose_is_correcting(mapper):
    assert wrist_match(mapper, 10.)
    mapper.publish_status()
    sink = mapper.status_publishers["wrist"]
    assert json.loads(sink.values[-1].data)["tracking_mode"] == "map_match"
    head = mapper.cameras["head"]
    correction = np.eye(4)
    correction[1, 3] = .3
    assert head.fusion.observe(correction, np.eye(4), mapper.now, mapper.now, verified=True)
    mapper.publish_status()
    wrist = json.loads(sink.values[-1].data)
    assert wrist["confirmed"] and not wrist["fusion"]["correcting"]
    assert wrist["tracking_mode"] == "vio_only"


def test_stationary_wrist_holds_its_map_transform_and_uses_its_vio(mapper):
    wrist = mapper.cameras["wrist"]
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    assert wrist.stationary_correction[0, 3] == pytest.approx(10.)
    assert not wrist_match(mapper, 10.030)

    head_pose, wrist_pose, wrist_odom = np.eye(4), np.eye(4), np.eye(4)
    head_pose[0, 3], wrist_pose[0, 3], wrist_odom[0, 3] = .020, 12.030, 2.
    assert mapper.commit_result(S(view="head", generation=0, input_generation=0,
                                  tracking_epoch=0, stamp_ns=mapper.now), {
        "mapped": True, "map_from_imu": head_pose, "verified_relocalization": True,
        "map_revision": 2, "landmarks": 20, "raw_landmarks": 20, "keyframes": 3,
        "localization_ready": True, "wrist_updates": [{
            "camera_id": 2, "localized": True, "tracking_epoch": 0,
            "map_from_imu": wrist_pose, "odom_from_imu": wrist_odom,
            "source_ns": wrist.fusion.source_ns, "map_revision": 2,
            "reason": None, "alignment": {},
        }],
    }, np.eye(4))
    for _ in range(5):
        publish_frame(mapper, wrist_x=2.002)
    assert mapper.pose_publishers["head"].values[-1].pose.position.x > .001
    assert mapper.pose_publishers["wrist"].values[-1].pose.position.x == pytest.approx(12.002)
    assert wrist.fusion.raw[0, 3] == pytest.approx(10.)


@pytest.mark.parametrize("revision", [False, True])
def test_first_match_survives_motion_but_not_an_odometry_revision(mapper, revision):
    mapper.invalidate_camera("wrist")
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    advance(mapper, wrist_x=2.)
    publish_frame(mapper)
    wrist = mapper.cameras["wrist"]
    exposure = mapper.now
    publish_frame(mapper, wrist_x=5. if revision else 2.)
    mapper.on_tracking("wrist", "TRACKING")
    publish_frame(mapper, wrist_x=5.02 if revision else 2.02)
    assert wrist_match(mapper, 10., stamp=exposure) is not revision
    if revision:
        assert wrist.correction is None and wrist.resume_after_ns > exposure
    else:
        assert wrist.reference_anchors[-1][1]["source_ns"] == exposure
        assert wrist.reference_anchors[-1][1]["position_m"][0] == pytest.approx(12.)
        publish_frame(mapper, wrist_x=2.03)
        assert mapper.pose_publishers["wrist"].values[-1].pose.position.x == pytest.approx(12.03)


def test_delayed_anchor_only_retires_stereo_windows_before_its_exposure(mapper):
    mapper.invalidate_camera("wrist")
    mapper.on_tracking("wrist", "TRACKING")
    advance(mapper, wrist_x=2.)
    wrist = mapper.cameras["wrist"]
    wrist.motion = WristMotion()
    exposure = mapper.now
    for _ in range(6):
        publish_frame(mapper)
    velocity = np.array([1., 0., 0.])
    old = Drift(exposure - 200_000_000, exposure + 50_000_000, velocity, .01, 42)
    fresh = Drift(exposure + 50_000_000, exposure + 300_000_000, velocity, .01, 42)
    wrist.motion.record_excess(old)
    wrist.motion.record_excess(fresh)
    assert wrist_match(mapper, 10., stamp=exposure)
    assert list(wrist.motion.excess) == [fresh]
    wrist.motion.excess.clear()
    wrist.motion.record_excess(old)
    assert not wrist.motion.excess


def test_short_wrist_movement_reacquires_before_returning_to_hold(mapper):
    wrist = mapper.cameras["wrist"]
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    last_static = mapper.now
    mapper.on_tracking("wrist", "TRACKING")
    publish_frame(mapper, wrist_x=2.02)
    mapper.on_tracking("wrist", "TRACKING_STATIC")

    assert wrist.resume_after_ns == last_static
    assert not wrist_match(mapper, 10.03, stamp=last_static)
    assert not wrist_match(mapper, 10.06)
    assert mapper.pose_publishers["wrist"].values[-1].pose.position.x == pytest.approx(12.02)
    assert wrist.stationary_correction is not None
    assert wrist_match(mapper, 10.03)
    assert wrist.resume_after_ns is None and wrist.stationary_correction is None
    assert wrist.correction[0, 3] == pytest.approx(10.)

    for _ in range(15):
        publish_frame(mapper, wrist_x=2.02)
    assert 12.025 < mapper.pose_publishers["wrist"].values[-1].pose.position.x < 12.05
    assert wrist.stationary_correction is not None
    assert not mapper.wrist_match_allowed(wrist, mapper.now)


def test_stationary_wrist_checks_fresh_frames_without_accumulating_noise(mapper):
    wrist = mapper.cameras["wrist"]
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    held = wrist.stationary_correction.copy()
    for _ in range(29):
        publish_frame(mapper)
    assert not mapper.wrist_match_allowed(wrist, mapper.now)
    publish_frame(mapper)
    assert mapper.wrist_match_allowed(wrist, mapper.now)
    assert wrist_match(mapper, 10.03)
    assert wrist.reference_count == 1
    assert wrist.reference_anchors[-1][1]["position_m"][0] == pytest.approx(12.03)
    assert not mapper.wrist_match_allowed(wrist, mapper.now)
    for _ in range(30):
        publish_frame(mapper)
    assert not wrist_match(mapper, 10.20, verified=True)
    assert not mapper.wrist_match_allowed(wrist, mapper.now)
    assert wrist.diagnostics["reason"] == "stationary_disagreement"
    assert wrist.reference_count == 1
    np.testing.assert_allclose(wrist.stationary_correction, held)
    assert all(value.pose.position.x == pytest.approx(12.) for value in mapper.pose_publishers["wrist"].values)
    mapper.on_tracking("wrist", "TRACKING")
    publish_frame(mapper)
    assert wrist_match(mapper, 10.20, verified=True)
    assert wrist.stationary_correction is None


def test_static_wrist_can_localize_again_after_reset(mapper):
    wrist = mapper.cameras["wrist"]
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    publish_frame(mapper)
    assert wrist.stationary_correction is not None
    mapper.on_tracking("wrist", "RESTARTING")
    mapper.on_tracking("wrist", "TRACKING_STATIC")
    advance(mapper, wrist_x=2.)

    assert wrist.stationary_correction is None and wrist.resume_after_ns is None
    assert wrist_match(mapper, 10.)
    mapper.publish_poses()
    assert wrist.stationary_correction[0, 3] == pytest.approx(10.)


@pytest.mark.parametrize("name", ["head", "wrist"])
@pytest.mark.parametrize("status", RESET_STATES)
def test_sdk_restart_never_reuses_old_common_map_without_a_new_match(mapper, name, status):
    node = mapper
    node.on_tracking(name, status)
    node.on_tracking(name, "TRACKING")
    advance(node)
    node.publish_poses()
    state = node.cameras[name]
    assert state.clock.ready
    assert state.correction is None
    assert state.tracking_epoch == 1
    assert not node.pose_publishers[name].values
    if name == "head":
        assert node.generation == 1
        assert all(s.correction is None for s in node.cameras.values())
        assert len(node.backend_calls) == 1
    else:
        assert node.generation == 0
        assert node.cameras["head"].correction is not None
        assert node.pose_publishers["head"].values

@pytest.mark.parametrize("name", ["head", "wrist"])
def test_repeated_restart_status_does_not_repeat_map_reset(mapper, name):
    mapper.on_tracking(name, "RESTARTING")
    mapper.on_tracking(name, "RESTARTING")
    mapper.on_tracking(name, "NOT_INITED")
    assert mapper.cameras[name].tracking_epoch == 1
    assert len(mapper.backend_calls) == (1 if name == "head" else 0)

@pytest.mark.parametrize("status", ["TRACKING_STATIC", "TRACKING_LOST", "DATA_LOST"])
def test_nonreset_tracking_changes_preserve_the_existing_coordinate_frame(mapper, status):
    mapper.on_tracking("wrist", status)
    mapper.on_tracking("wrist", "TRACKING")
    advance(mapper, wrist_x=2.)
    mapper.publish_poses()
    assert mapper.cameras["wrist"].tracking_epoch == 0
    assert [p.pose.position.x for p in mapper.pose_publishers["wrist"].values] == [12.]

@pytest.mark.parametrize("name", ["head", "wrist"])
def test_startup_without_a_previous_vio_session_does_not_reset_a_map(mapper, name):
    mapper.cameras[name] = CameraState()
    mapper.on_tracking(name, "NOT_INITED")
    assert mapper.cameras[name].tracking_epoch == 0
    assert not mapper.backend_calls

@pytest.mark.parametrize("name", ["head", "wrist"])
@pytest.mark.parametrize("renew", [False, True])
def test_inflight_result_cannot_cross_an_sdk_restart_or_input_renewal(mapper, name, renew):
    item = S(view=name, generation=mapper.generation, input_generation=mapper.input_generation,
             tracking_epoch=mapper.cameras[name].tracking_epoch, stamp_ns=mapper.now)
    if renew:
        mapper.on_input_reconnect()
    else:
        mapper.on_tracking(name, "RESTARTING")
    result = {"mapped": True, "localized": True, "verified_relocalization": True,
              "map_from_imu": np.eye(4).tolist(), "map_revision": 7,
              "landmarks": 20, "wrist_updates": [], "localization_ready": True,
              "keyframes": 3, "raw_landmarks": 20}
    assert mapper.commit_result(item, result, np.eye(4)) is False
    calls = len(mapper.backend_calls)
    assert mapper.request(item, "map" if name == "head" else "localize") is None
    assert len(mapper.backend_calls) == calls

def test_wrist_reacquires_using_only_a_new_geometric_match(mapper):
    mapper.on_tracking("wrist", "RESTARTING")
    mapper.on_tracking("wrist", "TRACKING")
    advance(mapper)
    mapper.publish_poses()
    assert not mapper.pose_publishers["wrist"].values
    state = mapper.cameras["wrist"]
    correction = np.eye(4)
    correction[0, 3] = 12.
    assert mapper.update_correction(state, correction, mapper.now,
                                   partial(state.fusion.observe, verified=True))
    advance(mapper, seconds=22)
    mapper.publish_poses()
    assert state.tracking_epoch == 1
    assert [p.pose.position.x for p in mapper.pose_publishers["wrist"].values] == [12.]


@pytest.mark.parametrize("name", ["head", "wrist"])
def test_status_exposes_the_pose_invalidation_boundary(mapper, name):
    import json
    mapper.on_tracking(name, "RESTARTING")
    mapper.publish_status()
    value = json.loads(mapper.status_publishers[name].values[-1].data)
    assert value["tracking_epoch"] == 1
    assert value["last_pose_reset_wall_ns"] == mapper.now
    assert value["localized"] is False

@pytest.mark.parametrize("name", ["head", "wrist"])
def test_clock_resynchronization_reports_a_new_boundary_without_discarding_spatial_calibration(mapper, name):
    previous = mapper.cameras[name].correction
    mapper.now = 20_000_000_000
    mapper.on_vio(name, message(15))
    state = mapper.cameras[name]
    assert state.tracking_epoch == 1
    assert state.last_pose_reset_wall_ns == mapper.now
    assert state.correction is previous
    assert mapper.generation == 0

def test_geometry_change_reports_a_new_pose_boundary(mapper):
    state = mapper.cameras["wrist"]
    state.info = S(width=640, height=480, header=S(frame_id="wrist_left"),
                   p=[500.,0.,320.,0.,0.,500.,240.,0.,0.,0.,1.,0.],
                   r=np.eye(3).ravel().tolist())
    mapper.inputs = {"wrist":{"imu_frame":"wrist_imu", "center_left_frame":"left", "center_right_frame":"right"}}
    mapper.tf_buffer = S(can_transform=lambda *a:True)
    mapper.lookup = lambda *a:np.eye(4)
    mapper.now = 15_000_000_000
    assert mapper.configure("wrist")
    assert state.tracking_epoch == 1
    assert state.last_pose_reset_wall_ns == mapper.now
    assert state.correction is None


@pytest.mark.parametrize('wall_start_ns', [5_000_000_000, 1_794_840_000_000_000_000])
def test_wall_clock_correction_restarts_common_ticks_without_replaying_missed_time(mapper, wall_start_ns):
    class BoundedTicks(deque):
        def append(self, value):
            self.additions += 1
            assert self.additions <= 3, 'Unbounded catch-up across a wall-clock correction'
            super().append(value)
    ticks = BoundedTicks(mapper.pose_corrections, maxlen=1000)
    ticks.additions = 0
    mapper.pose_corrections = ticks
    previous_corrections = {n:s.correction.copy() for n,s in mapper.cameras.items()}
    for index in range(101):
        mapper.now = wall_start_ns + index * 10_000_000
        for name in mapper.names:
            msg = message(0, 2. if name == 'wrist' else 0.)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
                10_010_000_000 + index * 10_000_000, 1_000_000_000)
            mapper.on_vio(name, msg)
            mapper.on_frame_pose(name, msg.header, msg.pose)
    mapper.publish_poses()
    assert ticks.additions == 1
    for name, state in mapper.cameras.items():
        assert state.clock.ready and state.tracking_epoch == 1
        assert np.allclose(state.correction, previous_corrections[name])
        poses = mapper.pose_publishers[name].values
        assert poses and abs(poses[-1].header.stamp.sec - mapper.now // 1_000_000_000) <= 1
    assert mapper.pose_publishers['wrist'].values[-1].pose.position.x == pytest.approx(12.)
    # A posterior accepted in the new time domain must start moving right
    # away, even if the old wall clock was several seconds ahead.
    ticks.additions = 0
    assert wrist_match(mapper, 10.3, stamp=mapper.cameras["wrist"].latest_source_ns, verified=True)
    mapper.now += 100_000_000
    for name in mapper.names:
        msg = message(11, 2. if name == "wrist" else 0.)
        msg.header.stamp.nanosec = 110_000_000
        mapper.on_frame_pose(name, msg.header, msg.pose)
    mapper.publish_poses()
    assert 12. < mapper.pose_publishers["wrist"].values[-1].pose.position.x <= 12.015001
    assert mapper.cameras["head"].fusion.covariance[0, 0] < .001


def test_clock_restart_resets_wrist_image_sampling_deadline(mapper):
    mapper.cameras["wrist"].next_image = 100_000_000_000
    mapper.invalidate_camera("wrist")
    assert mapper.cameras["wrist"].next_image == 0


def test_no_wrist_extraction_or_wait_for_pose_while_map_builds(mapper):
    mapper.reset_map(None, None)
    mapper.backend_calls.clear()
    mapper.prepare(S(view="wrist", generation=mapper.generation, input_generation=0, tracking_epoch=0))
    assert mapper.cameras["wrist"].diagnostics["reason"] == "map_not_ready"
    assert mapper.backend_calls == []
    assert not mapper.prepared.pending
    assert mapper.last_reset_reason == "requested"


@pytest.mark.parametrize("needs_features", [False, True])
def test_track_before_extraction_and_retry_same_exposure_once(mapper, needs_features):
    state = mapper.cameras["wrist"]
    state.track_until_ns = mapper.now + 1_000_000_000
    item = S(view="wrist", stamp_ns=mapper.now, generation=mapper.generation, input_generation=0,
             tracking_epoch=0, mask_ratio=.2, gray=[np.zeros((100, 90), np.uint8)], odom=np.eye(4))
    calls = []

    def extract(_image):
        calls.append("extract")
        return S(keypoints=np.array([[5., 20.], [5., 95.]]), descriptors=np.ones((2, 256)))

    def request(command, **args):
        assert args["stamp_ns"] == item.stamp_ns
        if command == "accept":
            calls.append("accept")
            return
        assert args["gripper_mask_height_ratio"] == .2
        if args.get("track_landmarks"):
            calls.append("track")
            assert "arrays" not in args
            if needs_features:
                return {"needs_features": True, "localized": False}
        else:
            calls.append("search")
            assert len(args["arrays"][0]) == 1
        pose = np.eye(4)
        pose[0, 3] = 10.
        return {"localized": True, "map_from_imu": pose, "verified_relocalization": False,
                "match_method": "reference" if needs_features else "landmark_tracking",
                "map_revision": 2, "track_until_ns": mapper.now + 500_000_000}

    mapper.features = S(extract=extract)
    mapper.backend.request = request
    mapper.process(item)
    assert calls == ["track", *(["extract", "search"] if needs_features else []), "accept"]
    assert len(state.match_results) == 1
    assert state.match_rates(state.match_results[0][0])["reference_match_hz"] == (.1 if needs_features else 0.)
    assert state.reference_count == int(needs_features)
    assert state.track_until_ns == mapper.now + 500_000_000
    state.wait_for_new_match()
    assert state.track_until_ns == 0


@pytest.mark.parametrize("tracked", [True, False])
def test_recently_solved_reference_gets_one_cheap_followup_without_queue_starvation(mapper, tracked):
    def frame(offset):
        return S(view="wrist", stamp_ns=mapper.now + offset, input_generation=0, generation=0,
                 tracking_epoch=0, gray=[np.zeros((42, 42), np.uint8)], mask_ratio=0., odom=np.eye(4))

    reference, pending, latest = frame(0), frame(300_000_000), frame(550_000_000)
    calls = []
    mapper.features = S(extract=lambda image: S(keypoints=np.array([[30., 30.]]), descriptors=np.zeros((1, 256))))

    def solve(command, **args):
        if command == "accept":
            return
        fast = args.get("track_landmarks", False)
        calls.append((args["stamp_ns"], fast))
        if fast:
            assert "arrays" not in args
            if not tracked:
                return {"localized": False, "needs_features": True}
            mapper.prepared.put_nowait(latest)
        return {"localized": True, "verified_relocalization": False, "map_revision": 2,
                "map_from_imu": mapper.cameras["wrist"].correction,
                "match_method": "landmark_tracking" if fast else "reference",
                "track_until_ns": mapper.now + 1_000_000_000}

    mapper.backend.request = solve
    mapper.prepared.put_nowait(pending)
    mapper.process(reference)
    assert calls == [(reference.stamp_ns, False), (pending.stamp_ns, True)]
    assert mapper.cameras["wrist"].reference_count == 1
    if tracked:
        assert mapper.prepared.get_nowait() is latest
    else:
        mapper.process(mapper.prepared.get_nowait())
        assert calls[2:] == [(pending.stamp_ns, False)]
        assert mapper.cameras["wrist"].reference_count == 2


def test_rolled_reference_cancels_virtual_pose_and_retries_uncropped_after_a_miss(mapper):
    wrist = mapper.cameras["wrist"]
    mapper.cameras["head"].image_up = np.array([0., -1.])
    extrinsic = np.array([[0., 0., -1., .03], [0., 1., 0., .01],
                          [1., 0., 0., 0.], [0., 0., 0., 1.]])
    wrist.model = dict(imu_from_camera=extrinsic.tolist(), intrinsics=[50., 50., 40., 40.])
    item = S(view="wrist", stamp_ns=mapper.now, input_generation=0, generation=0, tracking_epoch=0,
             gray=[np.zeros((80, 80), np.uint8)], mask_ratio=0., odom=np.eye(4))
    mapper.features = S(extract=lambda image: S(keypoints=np.array([[30., 30.]]),
                                               descriptors=np.zeros((1, 256))))
    queries = []
    physical = wrist.correction.copy()

    def solve(command, **args):
        if command == "accept":
            return
        pose = np.asarray(args["odom_from_imu"])
        queries.append(pose)
        if len(queries) == 2:
            return {"localized": False, "map_revision": 3, "reason": "no_geometric_match"}
        return {"localized": True, "verified_relocalization": False, "map_revision": 3,
                "map_from_imu": physical @ pose, "match_method": "reference"}

    mapper.backend.request = solve
    for expected in (90., 90., 0., 90.):
        item.stamp_ns += 250_000_000
        mapper.process(item)
        assert wrist.diagnostics["query_roll_deg"] == pytest.approx(expected)
        assert wrist.diagnostics["confirmed"] == (len(queries) != 2)
        np.testing.assert_allclose(wrist.fusion.raw, physical, atol=1.e-10)
        np.testing.assert_array_equal(item.odom, np.eye(4))
    np.testing.assert_allclose(queries[2], np.eye(4))
    assert not np.allclose(queries[0], queries[2])
    now = wrist.match_results[-1][0]
    status = wrist.match_status(now)
    assert status["reference_count"] == 3
    assert len(status["reference_anchors"]) == 3
    anchor = status["reference_anchors"][-1]
    assert anchor["stamp_ns"] == anchor["source_ns"] == item.stamp_ns
    np.testing.assert_allclose(anchor["position_m"], physical[:3, 3])
    np.testing.assert_allclose(anchor["orientation_xyzw"], [0., 0., 0., 1.], atol=1.e-12)
    assert wrist.match_status(now + 2.)["reference_anchors"] == []
    assert wrist.reference_count == 3
    wrist.clear_matches()
    assert wrist.match_status(now + 3.)["reference_age_sec"] is None
    assert not wrist.reference_count


def test_no_match_resumes_with_next_rank_only_for_this_wrist(mapper):
    item = S(view="wrist", stamp_ns=mapper.now, generation=mapper.generation, input_generation=0, tracking_epoch=0)
    assert not mapper.commit_result(item, {
        "map_revision": 2, "localized": False, "reason": "no_geometric_match",
        "reference_attempts": 2, "best_support": 4, "next_reference": 2,
        "match_failure": "insufficient_correspondences",
    }, np.eye(4))
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["wrist"].values[-1].data)
    assert status["best_support"] == 4 and status["tracking_mode"] == "vio_only"
    mapper.request(item, "localize")
    assert mapper.backend_calls[-1][1]["reference_offset"] == 2
    mapper.on_tracking("wrist", "RESTARTING")
    assert mapper.request(item, "localize") is None
    assert len(mapper.backend_calls) == 1
    assert "next_reference" not in mapper.cameras["wrist"].diagnostics


def test_stale_wrist_can_verify_another_reference_after_large_correction(mapper, monkeypatch):
    now = 30.
    monkeypatch.setattr("insight_capture.runtime.mapping.looper_node.time.monotonic", lambda: now)
    item = S(view="wrist", stamp_ns=mapper.now, generation=mapper.generation, input_generation=0, tracking_epoch=0)
    assert wrist_match(mapper, 10.)
    publish_frame(mapper)
    assert not wrist_match(mapper, 10.2)
    mapper.request(item, "localize")
    assert "verification_budget_ms" not in mapper.backend_calls[-1][1]
    now += 2.
    mapper.request(item, "localize")
    request = mapper.backend_calls[-1][1]
    assert request["search_budget_ms"] == 250 and request["verification_budget_ms"] == 1000
    state = mapper.cameras["wrist"]
    state.diagnostics = {"reason": "no_geometric_match"}
    mapper.request(item, "localize")
    assert mapper.backend_calls[-1][1]["verification_budget_ms"] == 1000
    state.tracking = "TRACKING_STATIC"
    state.stationary_correction = state.correction
    mapper.request(item, "localize")
    assert "verification_budget_ms" not in mapper.backend_calls[-1][1]
    state.tracking, state.stationary_correction = "TRACKING", None
    publish_frame(mapper, wrist_x=2.03)
    assert wrist_match(mapper, 10.2, verified=True)
    mapper.request(item, "localize")
    assert "verification_budget_ms" not in mapper.backend_calls[-1][1]


def test_only_confirmed_image_measurements_count_in_wrist_rate(mapper, monkeypatch):
    now = 30.
    monkeypatch.setattr("insight_capture.runtime.mapping.looper_node.time.monotonic", lambda: now)
    item = S(view="wrist", stamp_ns=mapper.now, generation=mapper.generation, received=now-.25,
             input_generation=0, tracking_epoch=0)
    ok = {"map_revision": 2, "localized": True, "verified_relocalization": False,
          "match_method": "landmark_tracking", "map_from_imu": np.eye(4)}
    ok["map_from_imu"][0, 3] = 10.
    assert mapper.commit_result(item, ok, np.eye(4))
    now += .25
    item.stamp_ns += 250_000_000
    assert not mapper.commit_result(item, {"map_revision": 2, "localized": False}, np.eye(4))
    now += .25
    item.stamp_ns += 250_000_000
    # A large unverified correction reaches PnP but is rejected by the filter.
    assert not mapper.commit_result(item, dict(ok, map_from_imu=np.eye(4)), np.eye(4))
    # A successful map refit of the first image must not mark this miss as fresh.
    head = S(view="head", generation=0, input_generation=0, tracking_epoch=0, stamp_ns=mapper.now)
    assert mapper.commit_result(head, {
        "mapped": True, "map_from_imu": np.eye(4), "verified_relocalization": True,
        "map_revision": 3, "landmarks": 20, "raw_landmarks": 20, "keyframes": 4,
        "localization_ready": True, "wrist_updates": [{
            "camera_id": 2, "localized": True, "tracking_epoch": 0,
            "map_from_imu": ok["map_from_imu"], "odom_from_imu": np.eye(4),
            "source_ns": mapper.now, "map_revision": 3, "alignment": {"retained": 10},
        }],
    }, np.eye(4))
    for _ in range(3):
        mapper.publish_status()
    status = json.loads(mapper.status_publishers["wrist"].values[-1].data)
    assert (status["match_attempt_hz"], status["match_hz"], status["match_age_sec"]) == (.3, .1, .75)
    assert status["reference_match_hz"] == 0.
    assert status["map_update_alignment"]["retained"] == 10 and not status["confirmed"]
    assert status["tracking_mode"] == "vio_only"
    now += 9.5
    state = mapper.cameras["wrist"]
    assert state.match_rates(now) == {"match_attempt_hz": .2, "match_hz": 0., "reference_match_hz": 0.}
    mapper.on_tracking("wrist", "RESTARTING")
    assert state.match_rates(now) == {"match_attempt_hz": 0., "match_hz": 0., "reference_match_hz": 0.}
    assert state.last_match == 0.


def test_input_renewal_flushes_pairs_but_preserves_map_until_sdk_reset(mapper):
    mapper.on_image("wrist", 0, message(10))
    extracting = mapper.work.get_nowait()
    assert mapper.current_input(extracting)
    mapper.sync.push_left(123, object())
    mapper.work.put_nowait(S(view="head"))
    mapper.prepared.put_nowait(S(view="wrist"))
    mapper.cameras["head"].next_image = 123
    mapper.on_input_reconnect()
    assert not mapper.current_input(extracting)
    assert mapper.sync.push_right(123, object()) is None
    assert not mapper.work.pending and not mapper.prepared.pending
    assert mapper.cameras["head"].next_image == 0
    assert mapper.generation == 0 and not mapper.backend_calls
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["head"].values[-1].data)
    assert status["map_point_count"] == 20 and status["localized"]
    assert status["transport_renewals"] == 1 and status["last_reconnect_wall_ns"] == mapper.now
    mapper.on_tracking("head", "TRACKING_LOST")
    assert mapper.generation == 0
    mapper.on_tracking("head", "RESTARTING")
    mapper.on_tracking("head", "NOT_INITED")
    mapper.publish_status()
    status = json.loads(mapper.status_publishers["head"].values[-1].data)
    assert status["last_reset_reason"] == "RESTARTING" and status["generation"] == 1
    assert status["map_point_count"] == status["map_update_hz"] == 0
    assert not status["localized"] and len(mapper.backend_calls) == 1


@pytest.mark.parametrize("renew", [False, True])
def test_wrist_inference_failure_cannot_override_the_head_or_a_new_input(mapper, renew):
    mapper.stop = threading.Event()
    mapper.on_image("wrist", 0, message(10))
    wrist = mapper.cameras["wrist"]
    original = wrist.diagnostics.copy()

    def fail(item):
        mapper.stop.set()
        if renew:
            mapper.on_input_reconnect()
        raise InferenceUnavailable("fixture")

    mapper.run(mapper.work, fail)
    assert mapper.stats["state"] == "mapping" and mapper.stats["localization_ready"]
    if renew:
        assert wrist.diagnostics == original
    else:
        assert wrist.diagnostics["state"] == "waiting_for_inference"
