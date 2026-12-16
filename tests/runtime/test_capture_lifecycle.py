"""Camera-free fault injection with an optional native localhost ROS recording."""

import asyncio
import json
import os
import multiprocessing
import socket
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from insight_capture.api.routes.recording import RecordingRoutes
from insight_capture.runtime import app, preflight
from insight_capture.runtime.anomaly import ActiveQcMonitor
from insight_capture.runtime.mapping.superglue_backend import IpcSuperGlueBackend, InferenceUnavailable
from insight_capture.runtime.mapping.superglue_ipc import receive_message, send_message
from insight_capture.runtime.recording import distributed
from insight_capture.runtime.recording.manager import RecordingManager


@pytest.mark.parametrize("pending_save", [False, True])
def test_shutdown_releases_monitors_without_abandoning_a_save(tmp_path, monkeypatch, pending_save):
    state = tmp_path / "state.json"
    ego = Mock(base="fixture")
    ego.cancel.return_value = {"status": "complete", "id": "fixture", "path": "fixture"}
    monkeypatch.setattr(distributed, "EgoParticipant", lambda _: ego)
    monkeypatch.setattr(distributed, "measure_clocks", lambda *a, **kw: {"ok": True})
    local = RecordingManager({}, 104, tmp_path, 1024 * 1024, [])
    local.clock_monitor = Mock()
    local.stop = Mock()
    local.status = Mock(return_value={"merge_state": "done"})
    if pending_save:
        (tmp_path / "metadata.yaml").touch()
        state.write_text(json.dumps({"phase": "stop_pending", "ego_url": ego.base, "jetson_path": str(tmp_path)}))
    manager = distributed.DistributedRecordingManager(local, {"clock_sample_interval_sec": 300}, state)
    manager.close()
    for thread in manager._monitors:
        thread.join(timeout=4)
        assert not thread.is_alive()
    local.clock_monitor.close.assert_called_once_with()
    local.stop.assert_not_called()
    if pending_save:
        saved = json.loads(state.read_text())
        assert saved["phase"] == "saved" and saved["local_saved"] and saved["remote_saved"]
        ego.cancel.assert_called_once()
    else:
        assert not state.exists()
        ego.cancel.assert_not_called()


def test_online_inference_recovers_without_recreating_client(tmp_path):
    path = tmp_path / "matcher.sock"
    with pytest.raises(InferenceUnavailable):
        IpcSuperGlueBackend(path)  # Offline tools still check before starting a job.
    client = IpcSuperGlueBackend(path, check_on_start=False)
    image = np.zeros((4, 4), np.uint8)
    with pytest.raises(InferenceUnavailable):
        client.extract(image)

    def respond():
        conn, _ = server.accept()
        with conn:
            request, frames = receive_message(conn)
            assert request["command"] == "extract" and frames == [image.tobytes()]
            send_message(conn, dict(ok=True, keypoints=1, descriptor_dim=2, inference_ms=1),
                         [bytes(8), bytes(8), bytes(4)])

    with socket.socket(socket.AF_UNIX) as server:
        server.bind(str(path))
        server.listen()
        server.settimeout(3)
        worker = threading.Thread(target=respond)
        worker.start()
        assert client.extract(image).keypoints.shape == (1, 2)
        worker.join(timeout=3)
        assert not worker.is_alive()


def test_executor_failure_keeps_stop_available_until_saved(tmp_path):
    state = dict(recording=True, merge_state="idle", recording_mode="capture", output_path="take")
    manager = SimpleNamespace(status=state.copy, is_recording=lambda: state["recording"],
                              rosbag_root=tmp_path, stop=Mock(return_value=dict(recording=False, merge_state="finalizing")))
    events = []
    node = SimpleNamespace(get_logger=Mock(), executor_failed=False)
    context = SimpleNamespace(node=node, recording_manager=manager, restart_requested=threading.Event())
    routes = RecordingRoutes(context)
    app._run_executor(SimpleNamespace(spin=Mock(side_effect=RuntimeError("executor"))), node)
    assert node.executor_failed
    qc = ActiveQcMonitor(node, manager, SimpleNamespace(add_anomaly=events.append), {"minimum_free_gb": 0})
    qc.poll()
    qc._pending_since["ros_executor_failed"] -= 5
    qc.poll()
    assert [event["code"] for event in events] == ["ros_executor_failed"]

    async def scenario():
        await routes._finalize_failed_recorder()
        manager.stop.assert_not_called()
        assert not context.restart_requested.is_set()
        with pytest.raises(RuntimeError, match="ROS"):
            await routes._start_with_preflight(topics=None, bag_name=None)
        result = await routes.stop_recording()
        assert result.status == 200
        manager.stop.assert_called_once()
        for phase in ("finalizing", "merging"):
            state.update(recording=False, merge_state=phase)
            await routes._finalize_failed_recorder()
            assert not context.restart_requested.is_set()
        state.update(merge_state="saved")
        async with routes._transition:
            await routes._finalize_failed_recorder()
            assert not context.restart_requested.is_set()
        await routes._finalize_failed_recorder()
        assert context.restart_requested.is_set()

    asyncio.run(scenario())


def test_inference_warning_does_not_override_pose_evidence(tmp_path, monkeypatch):
    cameras = [SimpleNamespace(name=name, topic="/" + name) for name in ("head", "left", "right")]
    pose = SimpleNamespace(name="left", topic="/pose", teleop_role="left_hand")
    statuses = {"insight9": dict(online=True, state="waiting_for_inference"),
                "left": dict(online=True, localized=True)}
    node = SimpleNamespace(cameras=cameras, poses=[pose], build_mapping_payload=lambda: dict(statuses=statuses),
                           last_pose_received_time={"left": time.monotonic()})
    manager = SimpleNamespace(rosbag_root=tmp_path, default_topics=[],
                              current_topic_catalog=lambda **kw: dict(topics=["/head", "/left", "/right", "/pose"]))
    monkeypatch.setattr(preflight, "evaluate_cameras", lambda *a, **kw: ({}, []))
    monkeypatch.setattr(preflight, "evaluate_calibration_cameras", lambda *a, **kw: ({}, []))
    check = preflight.CapturePreflight(node, manager, {"minimum_free_gb": 0})
    result = check.evaluate()
    assert result["ok"] and result["warnings"][0]["code"] == "inference_pending"
    statuses.clear()
    assert not check.evaluate()["ok"]
    assert check.evaluate(require_global_pose=False)["ok"]
    node.executor_failed = True
    assert not check.evaluate(require_global_pose=False)["ok"]


@pytest.mark.skipif(os.environ.get("INSIGHT_TEST_LOCAL_MCAP") != "1",
                    reason="opt in to a localhost ROS graph and native rosbag2 MCAP writer")
def test_native_writer_survives_executor_failure(tmp_path, monkeypatch):
    # Keep the native DDS runtime isolated from other GI / rosbag2 plugin tests.
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", os.environ.get("ROS_DOMAIN_ID", "104"))
    process = multiprocessing.get_context("spawn").Process(target=_record_fixture, args=(tmp_path,))
    process.start()
    process.join(timeout=75)
    if process.is_alive():
        process.terminate()
        process.join()
    assert process.exitcode == 0


def _record_fixture(tmp_path):
    from uuid import uuid4

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.serialization import deserialize_message
    from rosbags.rosbag2 import Reader
    from std_msgs.msg import String


    domain = int(os.environ["ROS_DOMAIN_ID"])
    topic = "/lifecycle_" + uuid4().hex
    rclpy.init(args=[])
    node = rclpy.create_node("fixture" + topic[1:])
    publisher = node.create_publisher(String, topic, 10)
    manager = RecordingManager({}, domain, tmp_path, 1024 * 1024, [topic])
    context = SimpleNamespace(node=node, recording_manager=manager, restart_requested=threading.Event())
    routes = RecordingRoutes(context)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def fail():
        raise RuntimeError("injected ROS callback failure")

    async def scenario():
        manager.start(bag_name="fixture", require_global_pose=False)
        for label in ("before", "after"):
            if label == "after":
                node.create_timer(0.01, fail)
                app._run_executor(executor, node)
                await routes._finalize_failed_recorder()
                assert node.executor_failed and not context.restart_requested.is_set()
            for i in range(20):
                publisher.publish(String(data=f"{label}-{i}"))
                await asyncio.sleep(.02)
        await asyncio.sleep(.2)
        await routes.stop_recording()
        await routes._finalize_failed_recorder()
        assert context.restart_requested.is_set()
        assert manager.status()["merge_state"] == "done", manager.status()["merge_error"]
        with Reader(tmp_path / "fixture") as reader:
            messages = [deserialize_message(raw, String).data for _, _, raw in reader.messages()]
        assert messages == [f"{label}-{i}" for label in ("before", "after") for i in range(20)]

    try:
        asyncio.run(scenario())
    finally:
        if manager.is_recording():
            manager.stop()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
