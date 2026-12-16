#!/usr/bin/env python3
"""Compose and run the field-capture runtime."""

from __future__ import annotations

import argparse
import contextlib
import os
from pathlib import Path
import threading
import traceback

try:
    import rclpy
    from rclpy.executors import (
        MultiThreadedExecutor, SingleThreadedExecutor,
        ExternalShutdownException, ShutdownException,
    )
except Exception:  # pragma: no cover - help and import work outside ROS
    rclpy = None
    MultiThreadedExecutor = None
    SingleThreadedExecutor = None

    class ExternalShutdownException(Exception):
        pass

    class ShutdownException(Exception):
        pass

from insight_capture.api import WebDashboardServer
from insight_capture.api.context import DashboardContext
from insight_capture.core.paths import PROJECT_ROOT, runtime_config_path
from insight_capture.runtime.bootstrap import (
    RuntimeSettings,
    build_recording_manager,
    configure_crash_diagnostics,
    load_runtime_settings,
)
from insight_capture.composition import build_runtime_services
from insight_capture.runtime.ros import PoseBridgeNode, make_image_qos, make_qos
from insight_capture.runtime.ros.network import configure_ros_network
from insight_capture.runtime.upgrade import initialize_capture_lock

__all__ = [
    "PoseBridgeNode",
    "default_runtime_config_path",
    "main",
    "make_image_qos",
    "make_qos",
    "parse_args",
]


def default_runtime_config_path() -> Path:
    """Return the runtime configuration path."""

    return runtime_config_path()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(PROJECT_ROOT / "config" / "cameras.json"))
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=os.environ.get("DASHBOARD_PORT", 8765))
    parser.add_argument("--webrtc-port", type=int, default=8766)
    parser.add_argument(
        "--web-root",
        default=str(PROJECT_ROOT / "web_dashboard" / "dist"),
    )
    parser.add_argument("--view-mode", choices=("3d",), default="3d")
    parser.add_argument("--pose-publish-hz", type=float, default=50.0)
    parser.add_argument(
        "--runtime-config",
        default=str(default_runtime_config_path()),
    )
    parser.add_argument("--rosbag-dir", "-rosbag-dir", default=None)
    return parser.parse_args()


def _run_executor(executor: "MultiThreadedExecutor", node: PoseBridgeNode) -> None:
    """Let the recorder watchdog drain the current Take before Docker recovery."""

    try:
        executor.spin()
    except (ExternalShutdownException, ShutdownException):
        return
    except Exception:
        node.executor_failed = True
        node.get_logger().fatal(
            "ROS executor failed. Restart deferred until capture and saving finish.\n"
            + traceback.format_exc()
        )


def _warn_for_storage_fallback(
    node: PoseBridgeNode,
    settings: RuntimeSettings,
) -> None:
    if not settings.storage_status["using_fallback"]:
        return
    storage_failure = (
        settings.storage_status.get("fallback_reason")
        or settings.storage_status["mounted_source"]
        or "not mounted"
    )
    node.get_logger().warning(
        "Configured recording drive is unavailable "
        f"({storage_failure}); "
        f"falling back to NVMe at {settings.rosbag_root}"
    )


def main() -> None:
    args = parse_args()
    crash_log = configure_crash_diagnostics()
    settings = load_runtime_settings(
        config_path=Path(args.config),
        runtime_config_path=Path(args.runtime_config),
        rosbag_dir=args.rosbag_dir,
    )
    if rclpy is None or MultiThreadedExecutor is None:
        raise RuntimeError("rclpy is not available in this environment")

    if any(camera.get("uq2168") for camera in settings.raw_config["cameras"]):
        initialize_capture_lock()
    os.environ.setdefault("ROS_DOMAIN_ID", str(settings.ros_domain_id))
    configure_ros_network(settings.raw_config, include_relay_links=True)
    rclpy.init(args=None)
    # Child ROS processes must use the middleware selected by this backend.
    os.environ["RMW_IMPLEMENTATION"] = rclpy.get_rmw_implementation_identifier()
    node = PoseBridgeNode(
        settings.config_path,
        runtime_config_path=settings.runtime_config_path,
        pose_publish_hz=args.pose_publish_hz,
        webrtc_port=args.webrtc_port,
    )
    node.get_logger().info(f"View mode={args.view_mode}")
    _warn_for_storage_fallback(node, settings)

    recording_manager = build_recording_manager(settings, node)
    recording_manager.start_orphan_recovery()
    node.recording_manager = recording_manager
    # Small ordered callbacks avoid thread-pool/GIL contention at high message rates.
    threads = node.ros_executor_threads
    executor = SingleThreadedExecutor() if threads == 1 else MultiThreadedExecutor(num_threads=threads or None)
    executor.add_node(node)
    spin_thread = threading.Thread(
        target=_run_executor,
        args=(executor, node),
        daemon=True,
        name="ros_executor",
    )
    spin_thread.start()

    web_root = Path(args.web_root) if args.web_root else None
    services = build_runtime_services(
        node=node,
        project_root=node.project_root,
        recording_manager=recording_manager,
        results_root=settings.results_root,
        runtime_config=settings.runtime_config,
    )
    context = DashboardContext(
        node=node,
        web_root=web_root.resolve() if web_root else None,
        project_root=node.project_root.resolve(),
        recording_manager=recording_manager,
        results_root=settings.results_root.resolve(),
        **services.dashboard_dependencies(),
    )
    server = WebDashboardServer(context, args.host, args.port)

    try:
        # Inside the try so a failed bind still shuts the node down cleanly.
        server.start()
        while rclpy.ok() and not context.restart_requested.wait(0.5):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
        services.active_qc.stop()
        recording_manager.close()
        executor.shutdown()
        node.close()
        node.destroy_node()
        with contextlib.suppress(Exception):
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        crash_log.close()


if __name__ == "__main__":
    main()
