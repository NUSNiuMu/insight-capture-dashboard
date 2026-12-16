"""aiohttp application factory and route table."""

from aiohttp import web

from .context import DashboardContext
from .middleware import (
    create_browser_write_origin_middleware,
    create_json_error_middleware, create_static_cache_middleware,
)
from .routes.preview import PreviewRoutes
from .routes.cameras import CameraRoutes
from .routes.diagnostics import DiagnosticRoutes
from .routes.mapping import MappingRoutes
from .routes.mobile import MobileCaptureRoutes
from .routes.native import NativePreviewRoutes
from .routes.optimization import OptimizationRoutes
from .routes.playback import PlaybackRoutes
from .routes.recording import RecordingRoutes
from .routes.time_sync import TimeSyncRoutes
from .routes.runtime import RuntimeRoutes
from .routes.sessions import SessionRoutes
from .routes.settings import SettingsRoutes
from .routes.static import StaticRoutes
from .routes.takes import TakeRoutes
from .routes.tasks import TaskRoutes
from .websocket import PoseWebSocketService


def create_app(context: DashboardContext) -> web.Application:
    app = web.Application(
        middlewares=[
            create_json_error_middleware(context),
            create_browser_write_origin_middleware(),
            create_static_cache_middleware(),
        ]
    )
    websocket = PoseWebSocketService(context)
    cameras = CameraRoutes(context)
    preview = PreviewRoutes(context)
    diagnostics = DiagnosticRoutes(context)
    native_preview = NativePreviewRoutes(context)
    mapping = MappingRoutes(context)
    recording = RecordingRoutes(context)
    mobile = MobileCaptureRoutes(context, recording)
    runtime = RuntimeRoutes(context)
    time_sync = TimeSyncRoutes(context)
    app.on_cleanup.append(time_sync.close)
    sessions = SessionRoutes(context)
    takes = TakeRoutes(context)
    tasks = TaskRoutes(context, recording)
    playback = PlaybackRoutes(context)
    optimization = OptimizationRoutes(context)
    settings = SettingsRoutes(context, recording)
    static = StaticRoutes(context)

    async def handle_health(_request: web.Request) -> web.Response:
        if getattr(context.node, "executor_failed", False):
            return web.json_response({"ok": False, "error": "ros_executor_failed"}, status=503)
        return web.json_response({"ok": True})

    app.router.add_get("/api/preview/webrtc", preview.websocket)
    app.router.add_get("/ws", websocket._handle_ws)
    app.router.add_get("/ws/native", native_preview._handle_stream)
    app.router.add_get("/healthz", handle_health)
    app.router.add_get("/api/cameras", cameras._handle_camera_snapshot)
    app.router.add_get("/api/diagnostics", diagnostics.snapshot)
    app.router.add_post(
        "/api/cameras/{camera_name}/browser-stats",
        cameras._handle_browser_stats,
    )
    app.router.add_get("/api/mapping", mapping._handle_snapshot)
    app.router.add_post("/api/mapping/reset", mapping._handle_reset)
    app.router.add_get("/api/cameras/{camera_name}/frame", cameras._handle_camera_frame)
    app.router.add_get("/api/images/capabilities", cameras._handle_image_capabilities)
    app.router.add_get("/api/recording/status", recording._handle_recording_status)
    app.router.add_get("/api/mobile/status", mobile.status)
    app.router.add_get("/api/mobile/commands/{command_id}", mobile.command_status)
    app.router.add_post("/api/mobile/{action}", mobile.command)
    app.router.add_get("/api/system/time", time_sync.snapshot)
    app.router.add_post("/api/system/time", time_sync.synchronize)
    app.router.add_get("/api/preflight", runtime._handle_preflight)
    app.router.add_get("/api/system/status", runtime._handle_system_status)
    app.router.add_post("/api/system/status", runtime._handle_system_status)
    app.router.add_get("/api/sessions", sessions._handle_list)
    app.router.add_get("/api/tasks", tasks._handle_list)
    app.router.add_get("/api/tasks/{task_id}/recordings", tasks._handle_recordings)
    app.router.add_get("/api/tasks/{task_id}/recordings/{take_id}/recovered/{kind}", tasks._handle_recovered_file)
    app.router.add_post("/api/tasks", tasks._handle_create)
    app.router.add_get("/api/tasks/current", tasks._handle_current)
    app.router.add_post("/api/tasks/current", tasks._handle_current)
    app.router.add_post("/api/tasks/current/end", tasks._handle_end)
    app.router.add_post("/api/tasks/{task_id}/activate", tasks._handle_activate)
    app.router.add_post("/api/tasks/{task_id}/delete", tasks._handle_delete)
    app.router.add_post("/api/tasks/{task_id}/recordings/{take_id}/delete", tasks._handle_take_delete)
    app.router.add_put("/api/tasks/{task_id}", tasks._handle_update)
    app.router.add_post("/api/takes/current/reject", takes._handle_reject_current)
    app.router.add_get("/api/recording/topics", recording._handle_recording_topics)
    app.router.add_get(
        "/api/recording/storage/directories",
        recording._handle_recording_directories,
    )
    app.router.add_post(
        "/api/recording/storage/select",
        recording._handle_recording_directory_select,
    )
    app.router.add_post("/api/recording/start", recording._handle_recording_start)
    app.router.add_post("/api/recording/stop", recording._handle_recording_stop)
    app.router.add_get("/api/postprocessing/recordings", recording._handle_saved_recordings)
    app.router.add_post("/api/postprocessing/merge", recording._handle_saved_recording_merge)
    app.router.add_post(
        "/api/recording/vio-calibration/start",
        recording._handle_vio_calibration_start,
    )
    app.router.add_get("/api/rosbags", recording._handle_rosbag_list)
    app.router.add_delete("/api/rosbags/{bag_name}", recording._handle_rosbag_delete)
    app.router.add_post("/api/integrity/run", recording._handle_integrity_run)
    app.router.add_post("/api/scoring/run", recording._handle_scoring_run)
    app.router.add_get("/api/scoring/status", recording._handle_scoring_status)
    app.router.add_post("/api/playback/start", playback._handle_playback_start)
    app.router.add_post("/api/playback/activate", playback._handle_playback_activate)
    app.router.add_post("/api/playback/stop", playback._handle_playback_stop)
    app.router.add_get("/api/playback/status", playback._handle_playback_status)
    app.router.add_post(
        "/api/playback/browser-stats",
        playback._handle_playback_browser_stats,
    )
    app.router.add_get(
        "/api/playback/artifacts/{bag_name}/{filename}",
        playback._handle_playback_artifact,
    )
    app.router.add_post("/api/trajectory/clear", playback._handle_trajectory_clear)
    app.router.add_get("/api/optimization/inputs", optimization._handle_optimization_inputs)
    app.router.add_post("/api/optimization/start", optimization._handle_optimization_start)
    app.router.add_post("/api/optimization/stop", optimization._handle_optimization_stop)
    app.router.add_get("/api/optimization/status", optimization._handle_optimization_status)
    app.router.add_get("/api/optimization/trajectories", optimization._handle_optimization_trajectories)
    app.router.add_get("/api/optimization/runs", optimization._handle_optimization_runs)
    app.router.add_get("/api/settings", settings._handle_settings_get)
    app.router.add_post(
        "/api/settings/insight3-gripper-mask",
        settings._handle_settings_insight3_gripper_mask,
    )
    app.router.add_post("/api/settings/restart-backend", settings._handle_settings_restart)
    app.router.add_get("/asset", static._handle_asset)

    if context.web_root and context.web_root.exists():
        app.router.add_get("/", static._handle_mobile_page)
        app.router.add_get("/mobile", static._handle_mobile_page)
        static_root = context.web_root / "static"
        if static_root.exists():
            app.router.add_static("/static/", str(static_root), show_index=False)
        runs_root = context.project_root / "runs"
        runs_root.mkdir(exist_ok=True)
        app.router.add_static("/optimization-runs/", str(runs_root), show_index=False)

    app.on_startup.append(websocket._on_startup)
    app.on_startup.append(recording.start_watchdog)
    app.on_shutdown.append(mobile.shutdown)
    app.on_shutdown.append(recording.stop_watchdog)
    app.on_shutdown.append(playback._on_shutdown)
    app.on_shutdown.append(websocket._on_shutdown)
    return app
