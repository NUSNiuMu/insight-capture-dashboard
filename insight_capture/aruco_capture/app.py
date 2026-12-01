"""Single-page local capture service."""

import argparse
import asyncio
import ipaddress
import json
import os
import re
import shutil
import signal
import sqlite3
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np
from aiohttp import web

from . import action_table, export_views, preannotate, segment_settings, subtask_table
from .capture import RECORD_MODES, Capture, write_json
from .dataset import (
    align,
    connect,
    dataset_detail,
    dataset_export_index,
    delete_dataset,
    delete_session_from_dataset,
    export_runs,
    export_to_dataset,
    list_datasets,
    suggest_pause_segments,
    validate_segments,
)
from .pose import camera_view
from .pose_track import pose_settings, recompute, shutdown_pool, update_pose_settings
from . import pose_track


# Set by the page's recording-mode switch: main() then starts this program
# again, which comes up in the new mode.
RESTART = {"requested": False}


def damaged(exc):
    """A recording's database file is broken: SQLite's "database disk image is
    malformed" / "file is not a database", or a write cut off mid-way whose
    journal a read-only open cannot roll back ("attempt to write a readonly
    database")."""
    return type(exc) is sqlite3.DatabaseError or (
        isinstance(exc, sqlite3.OperationalError) and "readonly database" in str(exc)
    )


def damaged_message(name, exc):
    return (
        f"录制 {name} 的数据库文件损坏（{exc}）。在仓库根目录运行 "
        f"sudo python3 deploy/aruco/check_recordings.py {name} 查看，加 --repair 修复"
    )


def create_app(capture, annotation_url=""):
    # Sessions being exported or recomputed; recording waits for them too,
    # since both saturate the CPU.
    busy = set()
    pose_jobs, pose_tasks = {}, set()
    # Offline recomputes run one at a time, alongside recording if need be:
    # their workers sit at nice 19 and shrink to a quarter of the CPUs
    # while a recording is in progress.
    recomputing = set()
    recompute_lock = asyncio.Lock()
    recompute_batch = {"running": False, "done": 0, "total": 0, "current": None, "failed": [], "skipped": 0}
    # Pre-annotation runs one session at a time (one GPU behind the service)
    # and never blocks recording: it is mostly waiting on the service.
    draft_jobs, draft_tasks = {}, set()
    draft_lock = asyncio.Lock()
    # Background recomputes and drafts started or finished so far: /api/status
    # carries it, and the page reloads the recording list (and the open
    # recording) when it changes — a board recording is copied, then
    # recomputed and drafted with nobody clicking anything.
    job_events = {"count": 0}
    # Settable from the page; the env/CLI value is only the first default.
    service = {"url": preannotate.load_url(capture.root, annotation_url)}

    @web.middleware
    async def errors(request, handler):
        try:
            return await handler(request)
        except (ValueError, KeyError, TypeError, OSError, sqlite3.Error) as exc:
            # /api/sessions/{name}/…: say which recording's file is broken.
            name = request.match_info.get("name") if request.path.startswith("/api/sessions/") else None
            text = damaged_message(name, exc) if name and damaged(exc) else str(exc)
            return web.json_response({"error": text}, status=400)

    app = web.Application(middlewares=[errors])

    def session_path(name):
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise web.HTTPNotFound()
        path = capture.root / name
        if not (path / "session.json").is_file():
            raise web.HTTPNotFound()
        return path

    def session(request):
        return session_path(request.match_info["name"])

    def dataset_root(request):
        name = request.match_info["name"]
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise web.HTTPNotFound()
        return capture.root.parent / "lerobot_datasets" / name

    # Browsers heuristically cache files that have Last-Modified but no
    # Cache-Control, so after a redeploy they could keep running the old
    # frontend; force a (cheap, ETag-based) revalidation every load.
    no_cache = {"Cache-Control": "no-cache"}

    async def index(request):
        return web.FileResponse(Path(__file__).with_name("index.html"), headers=no_cache)

    async def asset(request):
        name = request.match_info["asset"]
        if name == "babylon.js":
            path = (
                Path(__file__).resolve().parents[2]
                / "web_dashboard/dist/static/babylon.js"
            )
        elif name in {"workbench.css", "workbench.js", "trajectory.js", "devices.js"}:
            path = Path(__file__).with_name(name)
        else:
            raise web.HTTPNotFound()
        return web.FileResponse(path, headers=no_cache)

    async def trajectory(request):
        # Only the new rows, and encoded after the capture lock is released.
        epoch, rows = capture.history_since(int(request.query.get("after", 0)))
        return web.json_response({"epoch": epoch, "rows": rows})

    # Edge mode (capture.json "edge"): the RDK X5 board records; this host
    # shows it live, starts / stops it and gets each session copied over.
    edge_mode = hasattr(capture.sources, "start_recording")

    async def status(request):
        value = capture.status()
        value["job_events"] = job_events["count"]
        if edge_mode:
            # The board's link, load and drops, and its recording in place of
            # Capture's own (which never records in this mode).
            value["edge"] = edge = capture.sources.status()
            record = edge.get("record") or {}
            if record.get("recording"):
                value["recording"] = record["recording"]
                value["elapsed_s"] = record.get("elapsed_s", 0)
                value["queue_drops"] = record.get("drops") or {}
                if record.get("error") and not value.get("error"):
                    value["error"] = "板子录制：" + record["error"]
        return web.json_response(value)

    async def devices(request):
        from .devices import scan_devices

        if request.method == "POST":
            if busy or capture.sources is None:
                raise ValueError("当前无法应用设备配置，请等待导出完成")
            settings = await request.json()
            await asyncio.to_thread(capture.sources.apply, settings)
        # The board's devices in edge mode, this host's otherwise.
        found = await asyncio.to_thread(getattr(capture.sources, "scan", None) or scan_devices)
        return web.json_response(
            {
                "available": found,
                "default_rgb": capture.default_rgb,
                "bindings": {
                    key: capture.config.get(key, []) for key in ("rgb", "serial")
                },
            }
        )

    async def insight(request):
        """The page's Insight9 panel (edge mode): wake / sleep / restart its
        camera program, reboot it, or refresh its status; the board does it."""
        if not edge_mode:
            raise ValueError("只有接 RDK 板子（edge 模式）时才能从页面控制 Insight9")
        body = await request.json()
        message = await asyncio.to_thread(capture.sources.insight_action, str(body.get("action", "")))
        return web.json_response({"message": message})

    async def serial_command(request):
        index = int(request.match_info["index"])
        if not 0 <= index < len(capture.config.get("serial", [])):
            raise web.HTTPNotFound()
        body = await request.json()
        command = body.get("command")
        if command == "start_cal":
            line = "start_cal"
        elif command == "end_cal":
            line = "end_cal"
        elif command == "opening_mm":
            line = json.dumps({"opening_mm": float(body["value"])})
        else:
            raise ValueError("未知标定命令")
        await asyncio.to_thread(capture.send_serial, index, line)
        return web.json_response({"sent": command})

    async def serial_log(request):
        index = int(request.match_info["index"])
        after = int(request.query.get("after", 0))
        with capture.lock:
            entries = [e for e in capture.serial_log.get(index, []) if e["seq"] > after]
            angle = capture.serial_angle.get(index)
        return web.json_response({"entries": entries, "angle": angle})

    def mode_switch_problem():
        """Why the recording mode cannot be switched right now (the switch
        restarts the workbench), or None."""
        if RESTART["requested"]:
            return "正在切换录制方式，工作台重启中"
        if capture.active or capture.draining:
            return "请先停止录制，再切换录制方式"
        if capture.reconfiguring:
            return "正在切换设备配置，请稍候再切换录制方式"
        if edge_mode and capture.sources.recording():
            return "板子正在录制，请先停止录制，再切换录制方式"
        if busy:
            return "正在导出，请等导出完成再切换录制方式"
        if recomputing or recompute_batch["running"]:
            return "正在离线重算，请等重算完成再切换录制方式"
        if any(job.get("running") for job in draft_jobs.values()):
            return "正在做静止检测或预标注，请稍候再切换录制方式"
        copying = edge_mode and capture.sources.sync.state.get("current")
        if copying:
            return f"正在从板子拷贝录制 {copying}，请等拷完再切换录制方式"
        return None

    async def record_mode(request):
        if request.method == "POST":
            target = (await request.json()).get("mode")
            problem = mode_switch_problem()
            if problem:
                raise ValueError(problem)
            await asyncio.to_thread(capture.switch_record_mode, target)
            RESTART["requested"] = True
            # Answer first, then stop as Ctrl+C would: main() closes everything
            # and starts the workbench again, in the new mode.
            asyncio.get_running_loop().call_later(0.5, signal.raise_signal, signal.SIGINT)
            print(f"[mode] 切换到{RECORD_MODES[target]}录制，重启工作台", flush=True)
            return web.json_response({"mode": target, "restarting": True})
        return web.json_response(
            {"mode": capture.record_mode, "board": capture.record_board, "blocked": mode_switch_problem()}
        )

    async def settings(request):
        if capture.active or (edge_mode and capture.sources.recording()):
            raise ValueError("录制中不能修改采样率、VIO 开关或定位方式")
        body = await request.json()
        fps = None
        if "fps" in body:
            fps = int(body["fps"])
            if not 1 <= fps <= 120:
                raise ValueError("fps 须在 1-120 之间")
        if "tracking" in body:
            # Validates and refuses during a recording or device switch; waits
            # for the writer thread to finish its current frame.
            await asyncio.to_thread(capture.set_tracking, body["tracking"])
        if fps is not None:
            capture.config["fps"] = fps
        if "vio_enabled" in body:
            capture.config["vio_enabled"] = bool(body["vio_enabled"])
        capture.save_devices()
        return web.json_response(
            {
                "fps": capture.config.get("fps", 20),
                "vio_enabled": capture.config.get("vio_enabled", True),
                "tracking": capture.tracking,
            }
        )

    async def table_marker_settings(request):
        """The page's 桌面坐标系 switch ({"enabled"}) and 标定桌面码 button
        ({"calibrate": true}); answers the table marker's state."""
        body = await request.json()
        if "enabled" in body:
            if capture.active or (edge_mode and capture.sources.recording()):
                raise ValueError("录制中不能切换桌面坐标系")
            await asyncio.to_thread(capture.set_table_marker, bool(body["enabled"]))
        if body.get("calibrate"):
            await asyncio.to_thread(capture.request_table_calibration)
        return web.json_response(capture.table_status())

    async def start(request):
        text = await request.text()
        label = json.loads(text).get("name") if text else None
        if edge_mode:
            # Recorded on the board: exports and recomputes here do not slow it.
            return web.json_response(
                {"recording": await asyncio.to_thread(capture.sources.start_recording, label)}
            )
        if busy:
            raise ValueError("请等待当前导出或离线重算完成，再开始录制")
        return web.json_response(
            {"recording": await asyncio.to_thread(capture.start, label)}
        )

    async def stop(request):
        if edge_mode:
            # The session is on the board; on_synced (below) takes it from
            # there once it is copied here.
            name = await asyncio.to_thread(capture.sources.stop_recording)
            return web.json_response({"stopped": name, "syncing": bool(name)})
        name = await asyncio.to_thread(capture.stop)
        if name:
            # In the background so stopping never waits on alignment or the network.
            task = asyncio.get_running_loop().create_task(after_stop(session_path(name)))
            draft_tasks.add(task)
            task.add_done_callback(draft_tasks.discard)
        return web.json_response({"stopped": name})

    async def after_stop(path):
        """Pause detection into a draft every time; then model pre-annotation
        replaces it if the service answers."""
        job = draft_jobs[path.name] = {
            "running": True, "queued": False, "done": 0, "total": 0,
            "error": None, "model": "", "stage": "pause",
        }
        job_events["count"] += 1
        try:
            segmentation = await asyncio.to_thread(segment_settings.load, capture.root)
            await asyncio.to_thread(preannotate.pause_draft, path, segmentation)
        except Exception as exc:  # reported to the page, not raised
            job["error"] = (
                damaged_message(path.name, exc) if damaged(exc)
                else "静止检测失败：" + (str(exc) or type(exc).__name__)
            )
        finally:
            job["running"] = False
            job_events["count"] += 1
        if service["url"]:
            await start_draft(path, required=False)

    async def start_draft(path, required):
        """Queue pre-annotation if the service answers; otherwise skip (or refuse)."""
        if draft_jobs.get(path.name, {}).get("running"):
            if required:
                raise ValueError("这条录制正在预标注，请稍候")
            return draft_jobs[path.name]
        url = service["url"]
        health = await asyncio.to_thread(preannotate.probe, url)
        if health is None:
            if required:
                raise ValueError(
                    "推理服务未配置或无法连接，不能预标注"
                    + (f"（{url}）" if url else "")
                )
            print(f"pre-annotation skipped for {path.name}: service unavailable", flush=True)
            return None
        job = draft_jobs[path.name] = {
            "running": True, "queued": True, "done": 0, "total": 0,
            "error": None, "model": health.get("model", ""),
        }
        job_events["count"] += 1

        def progress(done, total):
            job.update(done=done, total=total)

        async def run():
            try:
                async with draft_lock:
                    job["queued"] = False
                    table = await asyncio.to_thread(action_table.load, capture.root)
                    segmentation = await asyncio.to_thread(segment_settings.load, capture.root)
                    await asyncio.to_thread(
                        preannotate.run, path, url, table, job["model"], progress, segmentation
                    )
            except Exception as exc:  # reported to the page, not raised
                job["error"] = damaged_message(path.name, exc) if damaged(exc) else (str(exc) or type(exc).__name__)
            finally:
                job["running"] = False
                job_events["count"] += 1

        task = asyncio.get_running_loop().create_task(run())
        draft_tasks.add(task)
        task.add_done_callback(draft_tasks.discard)
        return job

    def draft_state(path):
        file = path / preannotate.DRAFT
        return {
            "draft": json.loads(file.read_text()) if file.is_file() else None,
            "job": draft_jobs.get(path.name),
        }

    async def draft(request):
        path = session(request)
        if request.method == "POST":
            if path.name == capture.active:
                raise ValueError("录制结束后才能预标注")
            await start_draft(path, required=True)
        return web.json_response(await asyncio.to_thread(draft_state, path))

    async def annotation_service(request):
        if request.method == "POST":
            body = await request.json()
            service["url"] = await asyncio.to_thread(
                preannotate.save_url, capture.root, body.get("url", "")
            )
        url = service["url"]
        health = await asyncio.to_thread(preannotate.probe, url)
        return web.json_response({"configured": bool(url), "url": url, "health": health})

    async def sessions(request):
        exported_index = await asyncio.to_thread(
            dataset_export_index, capture.root.parent / "lerobot_datasets"
        )
        rows = []
        for path in capture.root.glob("*/session.json"):
            value = json.loads(path.read_text())
            segments = json.loads((path.parent / "segments.json").read_text())
            rows.append(
                {
                    "name": path.parent.name,
                    "duration_s": value.get("duration_s", 0),
                    "status": value["status"],
                    "started_unix_ns": value.get("started_unix_ns"),
                    "streams": ["head"]
                    + [x["name"] for x in value["config"].get("rgb", [])],
                    "annotated": bool(segments),
                    "drafted": (path.parent / preannotate.DRAFT).is_file(),
                    "exported_to": exported_index.get(path.parent.name, []),
                    "pose_offline": (path.parent / pose_track.OFFLINE_DB).is_file(),
                    "recomputing": path.parent.name in recomputing,
                    "_order": value.get("started_unix_ns") or int(path.stat().st_mtime * 1e9),
                }
            )
        rows.sort(key=lambda r: r.pop("_order"), reverse=True)
        return web.json_response(rows)

    # Live previews are downscaled before they reach the browser: the page polls
    # every camera at the capture fps, and decoding four or five full-size JPEGs
    # that often swamps a weak browser (Firefox on the Jetson itself). libjpeg
    # decodes straight to half size (IMREAD_REDUCED_COLOR_2, cheap DCT scaling),
    # and each frame is shrunk once however many tabs ask for it. Recordings,
    # review frames and exports keep the full-resolution JPEG.
    preview_small = {}

    def shrink(payload):
        image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if image is None:
            return payload
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return jpeg.tobytes() if ok else payload

    async def preview(request):
        name = request.match_info["stream"]
        if name == "stereo":
            # The infrared tile (stereo tracking) is drawn at preview size from
            # the newest pair, so it skips the shrink below.
            payload = await asyncio.to_thread(capture.stereo_preview)
            if payload is None:
                raise web.HTTPNotFound(text="尚无图像")
            return web.Response(
                body=payload,
                content_type="image/jpeg",
                headers={"Cache-Control": "no-store"},
            )
        payload = capture.preview.get(name)
        if payload is None:
            raise web.HTTPNotFound(text="尚无图像")
        source, small = preview_small.get(name, (None, None))
        if payload is getattr(capture, "preview_small", {}).get(name):
            # Made at preview size already (the head frame while not recording).
            small = payload
        elif source is not payload:
            small = await asyncio.to_thread(shrink, payload)
            preview_small[name] = (payload, small)
        return web.Response(
            body=small,
            content_type="image/jpeg",
            headers={"Cache-Control": "no-store"},
        )

    async def frame(request):
        path = session(request)
        seconds = float(request.query.get("t", 0))
        stream = request.match_info["stream"]

        def lookup():
            with connect(path) as db:
                before = db.execute(
                    "SELECT payload,t FROM samples WHERE kind='image' AND name=? AND t<=? ORDER BY t DESC LIMIT 1",
                    (stream, seconds),
                ).fetchone()
                after = db.execute(
                    "SELECT payload,t FROM samples WHERE kind='image' AND name=? AND t>? ORDER BY t LIMIT 1",
                    (stream, seconds),
                ).fetchone()
                return min(
                    (r for r in (before, after) if r is not None),
                    key=lambda r: abs(r[1] - seconds),
                    default=None,
                )

        row = await asyncio.to_thread(lookup)
        if row is None or abs(row[1] - seconds) > 0.1:
            raise web.HTTPNotFound(text="此时刻图像缺失")
        return web.Response(body=row[0], content_type="image/jpeg")

    async def segments(request):
        path = session(request)
        if request.method == "POST":
            if path.name == capture.active or path.name in busy:
                raise ValueError("请等待录制、导出或离线重算完成")
            values = await request.json()
            validate_segments(
                values, json.loads((path / "session.json").read_text())["duration_s"]
            )
            write_json(path / "segments.json", values)
        return web.json_response(json.loads((path / "segments.json").read_text()))

    async def actions(request):
        if request.method == "POST":
            body = await request.json()
            filename = str(body.get("filename") or "")
            content = body.get("content")
            if not isinstance(content, str) or not content.strip():
                raise ValueError("动作表文件为空")
            table = action_table.parse(content, filename)
            return web.json_response(
                await asyncio.to_thread(action_table.save, capture.root, table, filename)
            )
        return web.json_response(await asyncio.to_thread(action_table.load, capture.root))

    async def auto_segments(request):
        path = session(request)

        def compute():
            meta, grid, state, video, good, report, _reasons = align(path)
            return suggest_pause_segments(
                grid, state, good, report["fps"], duration_s=meta["duration_s"],
                **segment_settings.load(capture.root),
            )

        return web.json_response(await asyncio.to_thread(compute))

    def review_data(path, include_samples):
        meta, grid, state, video, good, report, reasons = align(path)
        parts = json.loads((path / "segments.json").read_text())
        validate_segments(parts, meta["duration_s"])
        runs = export_runs(grid, good, parts)
        report["export_plan"] = {
            "episodes": len(runs),
            "frames": sum(len(r[0]) - 1 for r in runs),
            # rows whose frame was invalid and gets interpolated on export
            "interpolated_frames": int(sum((~good[r[0][:-1]]).sum() for r in runs)),
            "annotated_segments": len(parts),
        }
        write_json(path / "quality.json", report)
        result = {
            "quality": report,
            "pose": pose_state(path),
            "segments": parts,
            "streams": list(video),
            # The recording's reference is the table frame (table_marker.py).
            "table_frame": "table_marker" in meta,
            "duration_s": meta["duration_s"],
            "fps": report["fps"],
            # Older sessions have no gravity alignment; their reference is the
            # first head IMU pose, where the camera sits at imu_from_rgb.
            "camera_view": camera_view(
                meta.get("reference_from_rgb", meta.get("imu_from_rgb")),
                meta.get("calibration"),
                "reference_frame" in meta,
            ),
        }
        if include_samples:
            flags = []
            for key in (
                "left.position",
                "right.position",
                "left.gripper",
                "right.gripper",
            ):
                mask = [True] * len(grid)
                for start, end in report["missing_intervals"][key]:
                    for i in range(
                        round(start * report["fps"]),
                        min(len(grid), round(end * report["fps"])),
                    ):
                        mask[i] = False
                flags.append(mask)
            result["samples"] = [
                [
                    float(t),
                    *[int(f[i]) for f in flags],
                    *state[i].tolist(),
                    reasons["left"][i],
                    reasons["right"][i],
                ]
                for i, t in enumerate(grid)
            ]
        else:
            # Keep the original QC response usable by command-line callers.
            return report
        return result

    async def qc(request):
        return web.json_response(
            await asyncio.to_thread(review_data, session(request), False)
        )

    async def review(request):
        return web.json_response(
            await asyncio.to_thread(review_data, session(request), True)
        )

    def pose_state(path):
        return {**pose_settings(path), "job": pose_jobs.get(path.name)}

    async def pose(request):
        path = session(request)
        if request.method == "POST":
            if path.name in busy or path.name in recomputing:
                raise ValueError("请等待导出或离线重算完成，再切换轨迹")
            await asyncio.to_thread(update_pose_settings, path, await request.json())
        return web.json_response(await asyncio.to_thread(pose_state, path))

    def recompute_limit():
        size = pose_track.max_workers()
        return max(1, size // 4) if capture.active else size

    def queue_recompute(path, fast):
        """Start (or queue behind the one running) an offline recompute."""
        if path.name == capture.active:
            raise ValueError("这条录制还在进行中，停止后才能离线重算")
        if path.name in busy or path.name in recomputing:
            raise ValueError("这条录制正在导出或离线重算，请稍候")
        recomputing.add(path.name)
        job_events["count"] += 1
        job = pose_jobs[path.name] = {
            "running": True, "queued": True, "done": 0, "total": 0, "error": None, "fast": bool(fast),
        }

        def progress(done, total):
            job.update(done=done, total=total)

        async def run():
            try:
                async with recompute_lock:
                    job["queued"] = False
                    await asyncio.to_thread(recompute, path, progress, recompute_limit, bool(fast))
            except Exception as exc:  # reported to the page, not raised
                job["error"] = damaged_message(path.name, exc) if damaged(exc) else (str(exc) or type(exc).__name__)
            finally:
                job["running"] = False
                recomputing.discard(path.name)
                job_events["count"] += 1

        task = asyncio.get_running_loop().create_task(run())
        pose_tasks.add(task)
        task.add_done_callback(pose_tasks.discard)
        return task

    async def pose_recompute(request):
        path = session(request)
        if capture.reconfiguring:
            raise ValueError("正在切换设备配置，请稍候再离线重算")
        text = await request.text()
        queue_recompute(path, bool(text and json.loads(text).get("fast")))
        return web.json_response(pose_state(path))

    def stopped_sessions():
        rows = []
        for file in capture.root.glob("*/session.json"):
            value = json.loads(file.read_text())
            if value.get("status") == "stopped" and file.parent.name != capture.active:
                rows.append((value.get("started_unix_ns") or 0, file.parent))
        return [path for _, path in sorted(rows, key=lambda r: r[0], reverse=True)]

    async def recompute_all(request):
        if request.method == "POST":
            if recompute_batch["running"]:
                raise ValueError("一键离线重算正在进行，请等待完成")
            body = await request.json()
            only_missing, fast = bool(body.get("only_missing", True)), bool(body.get("fast"))
            chosen = set(body.get("sessions") or [])
            todo, skipped = [], 0
            for path in await asyncio.to_thread(stopped_sessions):
                if chosen and path.name not in chosen:
                    continue
                if (only_missing and (path / pose_track.OFFLINE_DB).is_file()) or path.name in busy or path.name in recomputing:
                    skipped += 1
                    continue
                todo.append(path)
            recompute_batch.update(running=bool(todo), done=0, total=len(todo), current=None, failed=[], skipped=skipped, fast=fast)

            async def run_all():
                try:
                    for path in todo:
                        recompute_batch["current"] = path.name
                        try:
                            await queue_recompute(path, fast)
                        except ValueError as exc:
                            recompute_batch["failed"].append({"name": path.name, "error": str(exc)})
                        error = pose_jobs.get(path.name, {}).get("error")
                        if error:
                            recompute_batch["failed"].append({"name": path.name, "error": error})
                        recompute_batch["done"] += 1
                finally:
                    recompute_batch.update(running=False, current=None)

            if todo:
                task = asyncio.get_running_loop().create_task(run_all())
                pose_tasks.add(task)
                task.add_done_callback(pose_tasks.discard)
        current = recompute_batch.get("current")
        return web.json_response({**recompute_batch, "job": pose_jobs.get(current) if current else None})

    async def drafts_all(request):
        body = await request.json()
        only_missing = bool(body.get("only_missing", True))
        chosen = set(body.get("sessions") or [])
        if await asyncio.to_thread(preannotate.probe, service["url"]) is None:
            raise ValueError("推理服务未配置或无法连接，不能一键预标注" + (f"（{service['url']}）" if service["url"] else ""))
        queued, skipped = [], 0
        for path in await asyncio.to_thread(stopped_sessions):
            if chosen and path.name not in chosen:
                continue
            annotated = json.loads((path / "segments.json").read_text()) if (path / "segments.json").is_file() else []
            # A pause-only draft (written on every stop) still lacks labels.
            if only_missing and (annotated or preannotate.has_model_draft(path)):
                skipped += 1
                continue
            if await start_draft(path, required=False):
                queued.append(path.name)
        return web.json_response({"queued": queued, "skipped": skipped})

    async def drafts_status(request):
        jobs = {name: job for name, job in draft_jobs.items() if job.get("running")}
        return web.json_response({"running": len(jobs), "jobs": jobs})

    async def segmentation(request):
        if request.method == "POST":
            await asyncio.to_thread(segment_settings.save, capture.root, await request.json())
        return web.json_response(await asyncio.to_thread(segment_settings.describe, capture.root))

    async def subtasks(request):
        """The subtask list every recording is labelled with (subtask_table.py)."""
        if request.method == "POST":
            return web.json_response(
                await asyncio.to_thread(subtask_table.save, capture.root, await request.json())
            )
        return web.json_response(await asyncio.to_thread(subtask_table.load, capture.root))

    async def export_catalog(request):
        names = [n for n in request.query.get("sessions", "").split(",") if n]
        rgb = []
        for name in names or [p.name for p in await asyncio.to_thread(stopped_sessions)]:
            try:
                meta = json.loads((session_path(name) / "session.json").read_text())
            except web.HTTPNotFound:
                continue
            for x in meta["config"].get("rgb", []):
                if x["name"] not in rgb:
                    rgb.append(x["name"])
        return web.json_response({
            "views": export_views.catalog(rgb),
            "fields": export_views.describe_fields(),
            "hand_crop_m": export_views.HAND_CROP_M,
        })

    async def delete_session(request):
        path = session(request)
        if path.name == capture.active:
            raise ValueError("正在录制这条记录，请先停止录制")
        if path.name in busy or path.name in recomputing:
            raise ValueError("这条录制正在导出或离线重算，请等待完成")
        if draft_jobs.get(path.name, {}).get("running"):
            raise ValueError("这条录制正在预标注，请等待完成")
        await asyncio.to_thread(shutil.rmtree, path)
        return web.json_response({"deleted": path.name})

    async def datasets_list(request):
        return web.json_response(
            await asyncio.to_thread(
                list_datasets, capture.root.parent / "lerobot_datasets"
            )
        )

    async def datasets_detail(request):
        return web.json_response(
            await asyncio.to_thread(dataset_detail, dataset_root(request))
        )

    async def datasets_export(request):
        if capture.active or capture.reconfiguring:
            raise ValueError("请先停止录制，再导出")
        output_root = dataset_root(request)
        body = await request.json()
        names = body.get("sessions")
        if not isinstance(names, list) or not names:
            raise ValueError("请至少选择一条录制记录")
        views = body.get("views") or None
        hand_crop_m = float(body["hand_crop_m"]) if body.get("hand_crop_m") else None
        if hand_crop_m is not None and not 0.05 <= hand_crop_m <= 1.0:
            raise ValueError("手部裁剪范围须在 0.05–1 m 之间")
        # LeRobot format of a new folder; an existing one keeps its own.
        version = body.get("version") or None
        done = []
        try:
            for name in names:
                path = session_path(name)
                if path.name in busy or path.name in recomputing:
                    raise ValueError(f"{name} 正在导出或离线重算，请稍后重试")
                busy.add(path.name)
                try:
                    done.append(
                        await asyncio.to_thread(export_to_dataset, path, output_root, views, hand_crop_m, version)
                    )
                except sqlite3.Error as exc:
                    if damaged(exc):
                        raise ValueError(damaged_message(name, exc)) from exc
                    raise
                finally:
                    busy.remove(path.name)
        except ValueError as exc:
            if done:
                raise ValueError(
                    f"{exc}（已成功导出 {len(done)} 条：{', '.join(names[: len(done)])}）"
                ) from exc
            raise
        return web.json_response(
            {
                "results": done,
                "detail": await asyncio.to_thread(dataset_detail, output_root),
            }
        )

    async def datasets_delete_session(request):
        output_root = dataset_root(request)
        session_name = request.match_info["session"]
        if not re.fullmatch(r"[A-Za-z0-9_-]+", session_name):
            raise web.HTTPNotFound()
        return web.json_response(
            await asyncio.to_thread(
                delete_session_from_dataset, output_root, session_name
            )
        )

    async def datasets_delete(request):
        output_root = dataset_root(request)
        await asyncio.to_thread(delete_dataset, output_root)
        return web.json_response({"deleted": output_root.name})

    def process_synced(path):
        """A session just copied from the board was recorded without poses:
        track the cubes offline, then draft segments as after a local stop."""
        try:
            task = queue_recompute(path, False)
        except ValueError as exc:
            print(f"[edge] {path.name} 未能自动离线重算：{exc}", flush=True)
            return

        def then(_):
            if not (pose_jobs.get(path.name) or {}).get("error"):
                follow = asyncio.get_running_loop().create_task(after_stop(path))
                draft_tasks.add(follow)
                follow.add_done_callback(draft_tasks.discard)

        task.add_done_callback(then)

    async def startup(app):
        if edge_mode:
            loop = asyncio.get_running_loop()
            capture.sources.set_on_synced(
                lambda path: loop.call_soon_threadsafe(process_synced, path)
            )

    async def cleanup(app):
        capture.close()
        await asyncio.to_thread(shutdown_pool)

    app.on_startup.append(startup)
    app.on_cleanup.append(cleanup)
    app.add_routes(
        [
            web.get("/", index),
            web.get("/assets/{asset}", asset),
            web.get("/api/live/trajectory", trajectory),
            web.get("/api/status", status),
            web.get("/api/devices", devices),
            web.post("/api/devices", devices),
            web.post("/api/edge/insight", insight),
            web.post("/api/settings", settings),
            web.get("/api/record-mode", record_mode),
            web.post("/api/record-mode", record_mode),
            web.post("/api/table-marker", table_marker_settings),
            web.post("/api/serial/{index}/command", serial_command),
            web.get("/api/serial/{index}/log", serial_log),
            web.post("/api/start", start),
            web.post("/api/stop", stop),
            web.get("/api/sessions", sessions),
            web.get("/api/action-table", actions),
            web.post("/api/action-table", actions),
            web.get("/api/annotation/service", annotation_service),
            web.post("/api/annotation/service", annotation_service),
            web.get("/api/sessions/{name}/draft", draft),
            web.post("/api/sessions/{name}/draft", draft),
            web.get("/api/preview/{stream}", preview),
            web.get("/api/sessions/{name}/frame/{stream}", frame),
            web.get("/api/sessions/{name}/segments", segments),
            web.post("/api/sessions/{name}/segments", segments),
            web.get("/api/sessions/{name}/segments/auto", auto_segments),
            web.get("/api/sessions/{name}/qc", qc),
            web.get("/api/sessions/{name}/review", review),
            web.get("/api/sessions/{name}/pose", pose),
            web.post("/api/sessions/{name}/pose", pose),
            web.post("/api/sessions/{name}/pose/recompute", pose_recompute),
            web.get("/api/pose/recompute-all", recompute_all),
            web.post("/api/pose/recompute-all", recompute_all),
            web.get("/api/drafts", drafts_status),
            web.post("/api/drafts/run-all", drafts_all),
            web.get("/api/segment-settings", segmentation),
            web.post("/api/segment-settings", segmentation),
            web.get("/api/subtask-table", subtasks),
            web.post("/api/subtask-table", subtasks),
            web.get("/api/export/catalog", export_catalog),
            web.delete("/api/sessions/{name}", delete_session),
            web.get("/api/datasets", datasets_list),
            web.get("/api/datasets/{name}", datasets_detail),
            web.post("/api/datasets/{name}/export", datasets_export),
            web.delete("/api/datasets/{name}/sessions/{session}", datasets_delete_session),
            web.delete("/api/datasets/{name}", datasets_delete),
        ]
    )
    return app


def use_dds_interfaces(config):
    """Limit Fast DDS to the addresses in capture.json "dds_interfaces".

    Fast DDS in ROS 2 Humble sends every sample to each address a subscriber
    announces. With Ethernet and Tailscale up next to Insight9's USB link, the
    Jetson announced three addresses and Insight9 pushed all its data over the
    USB link three times. Loopback stays in the list so the service also
    starts before Insight9 is plugged in (the head watchdog then rebuilds the
    participant). Must run before the first rclpy.init()."""
    addresses = config.get("dds_interfaces")
    if not addresses:
        return
    if os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        print("[dds] 已设置 FASTRTPS_DEFAULT_PROFILES_FILE，忽略 dds_interfaces", flush=True)
        return
    addresses = ["127.0.0.1"] + [str(ipaddress.IPv4Address(a)) for a in addresses if a != "127.0.0.1"]
    whitelist = "\n".join(f"          <address>{a}</address>" for a in addresses)
    profile = Path(tempfile.gettempdir()) / "aruco_capture_fastdds.xml"
    profile.write_text(
        f"""<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>aruco_capture_udp</transport_id>
      <type>UDPv4</type>
      <receiveBufferSize>33554432</receiveBufferSize>
      <interfaceWhiteList>
{whitelist}
      </interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="aruco_capture" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>aruco_capture_udp</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
"""
    )
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    print(f"[dds] Fast DDS 只用 {', '.join(addresses)}（{profile}）", flush=True)


def restart(env):
    """Run this program again in place (same process id, so Docker, or the
    terminal it was started from, keeps it)."""
    sys.stdout.flush()
    sys.stderr.flush()
    argv = list(getattr(sys, "orig_argv", None) or ["python3", "-m", "insight_capture.aruco_capture.app", *sys.argv[1:]])
    os.execve(sys.executable, [sys.executable, *argv[1:]], env)


def fall_back(capture, exc, env):
    """A recording mode chosen on the page that does not start: start again
    right away in the other one, and let the page say why. Only once: if that
    one fails too, the error stands."""
    if not capture.mode_from_page or env.get("ARUCO_MODE_FALLBACK"):
        return
    failed, other = capture.record_mode, "integrated" if capture.record_mode == "split" else "split"
    capture.switch_record_mode(other, failed={"mode": failed, "error": str(exc) or type(exc).__name__, "unix": time.time()})
    print(f"[mode] {RECORD_MODES[failed]}录制没有启动起来（{exc}），改回{RECORD_MODES[other]}录制", flush=True)
    try:
        capture.close()
    except Exception:  # best effort: the process is replaced next
        pass
    restart({**env, "ARUCO_MODE_FALLBACK": "1"})


def main():
    # The environment this run started with: a restart into the other recording
    # mode gets it back, not what this run set up for ROS and Fast DDS.
    start_env = dict(os.environ)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", type=Path, default=Path("config/devices/x86-aruco/capture.json")
    )
    parser.add_argument("--output", default="outputs/aruco-capture")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8770)
    parser.add_argument(
        "--annotation-url",
        default=os.environ.get("ARUCO_ANNOTATION_URL", ""),
        help="预标注推理服务地址，如 http://10.198.1.220:8780；留空则不预标注",
    )
    args = parser.parse_args()
    # capture.json, with the page's choices (_devices.json, _record_mode.json) over it.
    capture = Capture(args.config, args.output)
    config = capture.config
    try:
        if capture.record_mode == "split":
            # 分离式: Insight9, the USB cameras and the encoders hang off the RDK X5
            # board, which records them and streams them here (edge.py); no ROS here.
            from .edge import start_edge_layer

            start_edge_layer(capture)
            edge = config["edge"]
            print(f"[edge] 分离式录制：设备和录制在板子 {edge.get('host')}:{edge.get('port', 8765)} 上", flush=True)
            shutdown = capture.close  # also closes capture.sources (the live link)
        else:
            # 一体式: the devices hang off this host, which also records.
            os.environ["ROS_DOMAIN_ID"] = str(config["ros_domain_id"])
            use_dds_interfaces(config)
            from .sources import start_ros_layer

            ros_layer, watchdog_stop, watchdog = start_ros_layer(capture)
            print("[capture] 一体式录制：设备接在这台电脑上，在这里录制", flush=True)

            def shutdown():
                import rclpy

                watchdog_stop.set()
                capture.close()
                capture.sources.close()
                ros_layer.node.destroy_node()
                rclpy.try_shutdown()
                for worker in ros_layer.workers:
                    worker.join(2)
                watchdog.join(2)
    except Exception as exc:
        fall_back(capture, exc, start_env)
        raise

    try:
        web.run_app(
            create_app(capture, args.annotation_url.strip()),
            host=args.host,
            port=args.port,
        )
    finally:
        shutdown()
    if RESTART["requested"]:
        restart({key: value for key, value in start_env.items() if key != "ARUCO_MODE_FALLBACK"})


if __name__ == "__main__":
    main()