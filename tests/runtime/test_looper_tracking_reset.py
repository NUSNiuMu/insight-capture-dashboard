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
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, CompressedImage

from insight_capture.runtime.diagnostics import DiagnosticEvents
from insight_capture.runtime.mapping.looper_node import CameraState, LooperNode
from insight_capture.runtime.mapping.rig import LatestViewQueue
from insight_capture.runtime.mapping.superglue_backend import InferenceUnavailable
from insight_capture.runtime.mapping.synchronization import StereoPairSynchronizer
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


def test_insight1_jpeg_and_same_exposure_vio_localize_each_wrist(mapper, tmp_path):
    mapper.names = ("head", "insight1_a", "insight1_b")
    wrists = mapper.names[1:]
    mapper.inputs = {name: {"fisheye_jpeg": True, "imu_frame": name + "_camera_imu",
                            "center_left_frame": name + "_camera_left",
                            "center_right_frame": name + "_camera_right"} for name in wrists}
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
    mapper.tf_buffer = S(can_transform=lambda *a: True)
    mapper.right_info = None
    mapper.features = S(extract=lambda gray: S(keypoints=np.empty((0, 2)), descriptors=np.empty((0, 256))))

    def lookup(_imu, frame):
        result = np.eye(4)
        result[0, 3] = 0.02 if frame.endswith("left") else 0.06
        return result

    def request(command, **metadata):
        mapper.backend_calls.append((command, metadata))
        if command == "localize":
            result = np.array(metadata["odom_from_imu"])
            result[1, 3] = 1.
            return {"localized": True, "verified_relocalization": True, "map_revision": 12,
                    "map_from_imu": result.tolist(), "inliers": 22}

    mapper.lookup = lookup
    mapper.backend.request = request
    jpeg = cv2.imencode(".jpg", np.zeros((48, 64), np.uint8))[1].tobytes()
    for index, name in enumerate(wrists):
        state = mapper.cameras[name]
        state.clock.offset_ns, state.clock.samples = 0, 100
        info = state.info = CameraInfo(width=64, height=48, distortion_model="equidistant",
                                      k=[22., 0., 32., 0., 22., 24., 0., 0., 1.],
                                      d=[-.04, 0., 0., 0.])
        info.header.frame_id = name + "_camera_left"
        frame_pose = message(10, x=index + 1.)
        mapper.on_frame_pose(name, frame_pose.header, frame_pose.pose)
        image = CompressedImage(header=frame_pose.header, format="jpeg", data=jpeg)
        image.header.frame_id = info.header.frame_id
        mapper.on_image(name, 0, image)
        mapper.prepare(mapper.work.get_nowait())
        mapper.process(mapper.prepared.get_nowait())
        assert state.center[0, 3] == pytest.approx(.04)

    assert [command for command, _ in mapper.backend_calls] == ["camera", "localize", "accept"] * 2
    registered = [args for command, args in mapper.backend_calls if command == "camera"]
    assert [args["camera_id"] for args in registered] == [2, 3]
    assert all(args["camera"]["imu_from_camera"][0][3] == .02 for args in registered)
    queries = [args for command, args in mapper.backend_calls if command == "localize"]
    assert all(args["search_budget_ms"] == 250 and args["reference_offset"] == 0 for args in queries)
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
        state.fusion.observe(correction, native, node.now, node.now, verified=True)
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
    odom[0, 3] = state.buffer.lookup(state.latest_source_ns).translation[0]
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
