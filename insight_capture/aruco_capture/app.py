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
from collections import deque
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np
from aiohttp import web

from . import action_table, camera_frames, export_views, frame_info, lerobot_view, nas, preannotate, profiles, rawdata, segment_settings, subtask_table, teleop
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


WIP = "segments_wip.json"
REVIEWED_DRAFT = "segments_draft_reviewed.json"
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
    label_jobs = {}
    translate_jobs = {}

    class Cancelled(Exception):
        pass

    def job_progress(job):
        """Progress callback that also stops a job cancelled from the queue
        (between model requests: the one in flight finishes first)."""
        def progress(done, total):
            if job.get("cancel"):
                raise Cancelled()
            job.update(done=done, total=total)
        return progress

    def finish(job, exc=None):
        if isinstance(exc, Cancelled):
            job["error"], job["cancelled"] = "已取消", True
        elif exc is not None:
            job["error"] = str(exc) or type(exc).__name__
        job["running"] = False
        job["finished"] = time.time()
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
        elif name in {"workbench.css", "workbench.js", "trajectory.js", "devices.js", "lerobot.js", "datamanager.js"}:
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
    edge_mode = hasattr(getattr(capture, "sources", None), "start_recording")

    async def status(request):
        value = capture.status()
        value["job_events"] = job_events["count"]
        value["record_event"] = record_events[-1] if record_events else None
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

    async def device_connection(request):
        """释放外设 / 连接外设 ({"connected": bool}): give the USB cameras and
        encoder serial ports to other programs, or take them back."""
        if edge_mode or not hasattr(capture.sources, "set_connected"):
            raise ValueError("分离式录制的相机和编码器接在 RDK 板子上，这台电脑没有占用它们")
        connected = (await request.json()).get("connected")
        if not isinstance(connected, bool):
            raise ValueError("connected 须为 true 或 false")
        await asyncio.to_thread(capture.sources.set_connected, connected)
        return web.json_response({"peripherals_released": capture.peripherals_released})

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
        if any(job.get("running") for job in label_jobs.values()):
            return "正在做模型逐段标注，请稍候再切换录制方式"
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
            {
                "mode": capture.record_mode,
                "board": capture.record_board,
                "blocked": mode_switch_problem(),
                # What each mode's setup is called (profiles/split.json "_label").
                "labels": {mode: profiles.label(capture.config_path, mode) for mode in RECORD_MODES},
            }
        )

    async def settings(request):
        body = await request.json()
        if "record_name" in body:
            # The name controller-started recordings use (录制名称 on the page).
            name = str(body["record_name"] or "").strip()
            if name and not re.fullmatch(r"[A-Za-z0-9_-]+", name):
                raise ValueError("录制名称只能包含字母、数字、下划线和短横线")
            capture.config["record_name"] = name
        recording = capture.active or (edge_mode and capture.sources.recording())
        if recording and body.keys() - {"record_name"}:
            raise ValueError("录制中不能修改采样率、VIO 开关、定位方式或采集方式")
        if "capture_mode" in body:
            if body["capture_mode"] not in ("umi", "teleop"):
                raise ValueError("采集方式只能是 umi 或 teleop")
            if body["capture_mode"] == "teleop" and edge_mode:
                raise ValueError("RDK X5 采集板不支持遥操作采集，请先把“设备”切换到本机直连")
            capture.config["capture_mode"] = body["capture_mode"]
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
                "capture_mode": capture.config.get("capture_mode", "umi"),
                "record_name": capture.config.get("record_name", ""),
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

    async def begin(label):
        if edge_mode:
            # Recorded on the board: exports and recomputes here do not slow it.
            return await asyncio.to_thread(capture.sources.start_recording, label)
        if busy:
            raise ValueError("请等待当前导出或离线重算完成，再开始录制")
        return await asyncio.to_thread(capture.start, label)

    async def end(reason=None):
        if edge_mode:
            # The session is on the board; on_synced (below) takes it from
            # there once it is copied here.
            return await asyncio.to_thread(capture.sources.stop_recording)
        name = await asyncio.to_thread(capture.stop, reason) if reason else await asyncio.to_thread(capture.stop)
        if name:
            # In the background so stopping never waits on alignment or the network.
            task = asyncio.get_running_loop().create_task(after_stop(session_path(name)))
            draft_tasks.add(task)
            task.add_done_callback(draft_tasks.discard)
        return name

    async def start(request):
        text = await request.text()
        label = json.loads(text).get("name") if text else None
        return web.json_response({"recording": await begin(label)})

    async def stop(request):
        name = await end()
        return web.json_response({"stopped": name, **({"syncing": bool(name)} if edge_mode else {})})

    # 遥操作录制: the controller's Y button (through teleop.Link) and
    # POST /api/teleop/record run the same start / stop as the page buttons.
    # The page shows the newest event, so it follows recordings it did not start.
    record_events = deque(maxlen=20)
    loop_holder = {}

    async def record(action, source, reason=None):
        if action not in ("start", "stop", "toggle"):
            raise ValueError("action 只能是 start、stop 或 toggle")
        if action == "toggle":
            action = "stop" if capture.active else "start"
        error, name, elapsed = None, capture.active, None
        try:
            if action == "stop" and not capture.active:
                # Idempotent: the teleop program stops on quit whenever it
                # believes a recording runs; nothing to do is not an error.
                return {"recording": False, "session": None, "error": None, "elapsed_s": 0}
            if source != "watchdog" and not capture.teleop_mode():
                raise ValueError("采集系统未切换到遥操作模式（录制页“采集方式”）")
            if action == "start":
                name = await begin(capture.config.get("record_name"))
            else:
                elapsed = time.monotonic() - capture.started
                name = await end(reason)
        except ValueError as exc:
            error = str(exc)
        result = {"recording": bool(capture.active), "session": capture.active or name, "error": error,
                  "elapsed_s": elapsed}
        record_events.append({
            "seq": (record_events[-1]["seq"] + 1) if record_events else 1,
            "action": action, "source": source, "session": name, "error": error,
            "reason": reason, "at": time.time(),
        })
        return result

    def on_record(action, source, reason=None):
        """From the teleop link's thread: run on the server's loop and wait."""
        future = asyncio.run_coroutine_threadsafe(record(action, source, reason), loop_holder["loop"])
        return future.result(timeout=120)

    async def teleop_record(request):
        text = await request.text()
        action = (json.loads(text).get("action") if text else None) or "toggle"
        result = await record(str(action), "http")
        return web.json_response(result, status=400 if result["error"] else 200)

    async def teleop_status(request):
        link = getattr(capture, "teleop", None)
        return web.json_response({
            "capture_mode": capture.config.get("capture_mode", "umi"),
            "recording": capture.active,
            "stream": link.status() if link else None,
            "events": list(record_events),
        })

    async def after_stop(path):
        """Pause detection into a draft every time; then model pre-annotation
        replaces it if the service answers."""
        job = draft_jobs[path.name] = {
            "running": True, "queued": False, "done": 0, "total": 0,
            "error": None, "model": "", "stage": "pause",
            "kind": "pause", "session": path.name, "created": time.time(),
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
            job["finished"] = time.time()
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
            "kind": "draft", "session": path.name, "created": time.time(),
        }
        job_events["count"] += 1
        progress = job_progress(job)

        async def run():
            error = None
            try:
                async with draft_lock:
                    if job.get("cancel"):
                        raise Cancelled()
                    job["queued"] = False
                    job["started"] = time.time()
                    table = await asyncio.to_thread(action_table.load, capture.root)
                    segmentation = await asyncio.to_thread(segment_settings.load, capture.root)
                    await asyncio.to_thread(
                        preannotate.run, path, url, table, job["model"], progress, segmentation
                    )
            except Exception as exc:  # reported to the page, not raised
                error = RuntimeError(damaged_message(path.name, exc)) if damaged(exc) else exc
            finally:
                finish(job, error)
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

    # 模型逐段标注: the person's own segments, one model request each; the page
    # polls GET and applies the labels to segments whose bounds still match.
    async def label(request):
        path = session(request)
        if request.method == "POST":
            if path.name == capture.active:
                raise ValueError("录制结束后才能标注")
            if label_jobs.get(path.name, {}).get("running"):
                raise ValueError("这条录制正在逐段标注，请稍候")
            body = await request.json()
            segments = body.get("segments")
            if not isinstance(segments, list) or not segments:
                raise ValueError("没有要标注的片段")
            url = service["url"]
            health = await asyncio.to_thread(preannotate.probe, url)
            if health is None:
                raise ValueError("推理服务未配置或无法连接" + (f"（{url}）" if url else ""))
            job = label_jobs[path.name] = {
                "running": True, "queued": True, "done": 0, "total": 0,
                "error": None, "model": health.get("model", ""), "labels": None,
                "kind": "label", "session": path.name, "created": time.time(),
                "count": len(segments), "applied": False,
            }
            progress = job_progress(job)

            async def run():
                error = None
                try:
                    async with draft_lock:
                        if job.get("cancel"):
                            raise Cancelled()
                        job["queued"] = False
                        job["started"] = time.time()
                        table = await asyncio.to_thread(action_table.load, capture.root)
                        segmentation = await asyncio.to_thread(segment_settings.load, capture.root)
                        job["labels"] = await asyncio.to_thread(
                            preannotate.label_segments, path, url, table, segments,
                            str(body.get("task_id") or ""), progress, segmentation,
                            body.get("context") or [],
                        )
                except Exception as exc:  # reported to the page, not raised
                    error = exc
                finally:
                    finish(job, error)

            task = asyncio.get_running_loop().create_task(run())
            draft_tasks.add(task)
            task.add_done_callback(draft_tasks.discard)
        return web.json_response(label_jobs.get(path.name))

    async def label_applied(request):
        """The page applied (or dismissed) a finished job's labels: stop offering them."""
        job = label_jobs.get(session(request).name)
        if job and not job["running"]:
            job["applied"] = True
        return web.json_response(job)

    # 模型任务队列 (right-hand panel on 回放与标注): every pre-annotation and
    # per-segment labelling job, running and queued first, then recent ones.
    async def jobs(request):
        rows = [
            {k: v for k, v in job.items() if k not in ("labels", "targets", "results")}
            for job in [*draft_jobs.values(), *label_jobs.values(), *translate_jobs.values()]
            if job.get("kind")
        ]
        waiting = sorted((r for r in rows if r["running"] and r.get("queued")), key=lambda r: r["created"])
        for position, row in enumerate(waiting, 1):
            row["position"] = position
        active = [r for r in rows if r["running"] and not r.get("queued")]
        done = sorted((r for r in rows if not r["running"]), key=lambda r: r.get("finished", 0), reverse=True)
        return web.json_response({"jobs": active + waiting + done[:30]})

    async def cancel_job(request):
        kind, name = request.match_info["kind"], request.match_info["name"]
        job = {"draft": draft_jobs, "label": label_jobs}.get(kind, {}).get(name)
        if not job or not job["running"]:
            raise ValueError("任务已结束或不存在")
        job["cancel"] = True
        return web.json_response({k: v for k, v in job.items() if k != "labels"})

    async def translate(request):
        body = await request.json()
        items = body.get("items")
        if not isinstance(items, list) or not items:
            raise ValueError("没有要转换的标注")
        url = service["url"]
        if not url:
            raise ValueError("未配置推理服务，不能转换")
        table = await asyncio.to_thread(action_table.load, capture.root)
        # Listed in the 模型任务 panel, but not queued behind pre-annotation: a
        # translation is one short text request, it only waits for the model
        # request in flight.
        session_name = str(body.get("session") or "")
        # One entry per request: translations of one recording run side by side.
        # The result is kept with the segments it is for (bounds + the text
        # sent), so the page can fill it in whenever it returns — after a save,
        # a switch to another recording or a reload — instead of only if the
        # same page state is still there.
        key = f"{session_name}:{time.time()}"
        job = translate_jobs[key] = {
            "running": True, "queued": False, "done": 0, "total": 1, "error": None,
            "kind": "translate", "session": session_name, "created": time.time(), "count": len(items),
            "id": key, "targets": body.get("targets") or [], "results": None, "applied": False,
        }
        try:
            result = await asyncio.to_thread(preannotate.translate, url, items, table)
        except preannotate.ServiceDown as exc:  # a RuntimeError: would be a bare 500
            finish(job, exc)
            raise ValueError(str(exc)) from exc
        except Exception as exc:
            finish(job, exc)
            raise
        job["done"] = 1
        job["results"] = result
        finish(job)
        return web.json_response({"items": result, "id": key})

    async def translations(request):
        """Finished translations of one recording not filled in yet (GET), or
        mark some filled in (POST {"ids": [...]})."""
        name = session(request).name
        if request.method == "POST":
            ids = set((await request.json()).get("ids") or [])
            for job in translate_jobs.values():
                if job.get("id") in ids and job["session"] == name:
                    job["applied"] = True
        pending = [
            {k: job[k] for k in ("id", "targets", "results", "created")}
            for job in translate_jobs.values()
            if job["session"] == name and not job["running"] and not job["error"]
            and job.get("results") and job.get("targets") and not job.get("applied")
        ]
        return web.json_response(sorted(pending, key=lambda j: j["created"]))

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
        for path in capture.root.glob("[!.]*/session.json"):  # not .<name>.part downloads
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
                    "segment_count": len(segments),
                    "wip": (path.parent / WIP).is_file(),
                    "drafted": (path.parent / preannotate.DRAFT).is_file(),
                    "exported_to": exported_index.get(path.parent.name, []),
                    "pose_offline": (path.parent / pose_track.OFFLINE_DB).is_file(),
                    "capture_mode": value.get("capture_mode", "umi"),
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
            # The model draft as it stood when a person saved: comparing it with
            # segments.json measures how much review changed (tools/
            # preannotation_report.py). The unsaved work-in-progress is done with.
            draft = path / preannotate.DRAFT
            if preannotate.has_model_draft(path):
                shutil.copyfile(draft, path / REVIEWED_DRAFT)
            (path / WIP).unlink(missing_ok=True)
        return web.json_response(json.loads((path / "segments.json").read_text()))

    async def wip(request):
        """Unsaved segment edits, kept so a reload or crash does not lose them;
        segments.json is still written only by 保存全部标注."""
        path = session(request)
        file = path / WIP
        if request.method == "POST":
            body = await request.json()
            if not isinstance(body.get("segments"), list):
                raise ValueError("segments 须为列表")
            write_json(file, {"saved_unix_ns": time.time_ns(), "segments": body["segments"]})
        elif request.method == "DELETE":
            file.unlink(missing_ok=True)
        return web.json_response(json.loads(file.read_text()) if file.is_file() else None)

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
                meta.get("reference_from_rgb", camera_frames.pose_from_rgb(meta)),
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

    def is_teleop(path):
        return json.loads((path / "session.json").read_text()).get("capture_mode") == "teleop"

    def queue_recompute(path, fast):
        """Start (or queue behind the one running) an offline recompute."""
        if is_teleop(path):
            raise ValueError("遥操作录制的位姿来自机械臂，不需要离线重算")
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
        for file in capture.root.glob("[!.]*/session.json"):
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
                if (
                    (only_missing and (path / pose_track.OFFLINE_DB).is_file())
                    or path.name in busy or path.name in recomputing or is_teleop(path)
                ):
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
        rgb, teleop_chosen = [], False
        for name in names or [p.name for p in await asyncio.to_thread(stopped_sessions)]:
            try:
                meta = json.loads((session_path(name) / "session.json").read_text())
            except web.HTTPNotFound:
                continue
            teleop_chosen |= bool(names) and meta.get("capture_mode") == "teleop"
            for x in meta["config"].get("rgb", []):
                if x["name"] not in rgb:
                    rgb.append(x["name"])
        views = export_views.catalog(rgb)
        if teleop_chosen:
            # Crops project the pose into the head camera: not possible in the robot frame.
            views = [v for v in views if not v["id"].startswith("hand_crop_")]
        return web.json_response({
            "views": views,
            "teleop": teleop_chosen,
            "fields": export_views.describe_fields(teleop_chosen),
            "hand_crop_m": export_views.HAND_CROP_M,
            # The pose frame choices and conventions, one definition for page and export.
            "frames": frame_info.EXPORT_CHOICES,
            "frame_summary": frame_info.SUMMARY,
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

    NEW_NAME = re.compile(r"[A-Za-z0-9_-]{1,120}")

    def new_name(body, where):
        name = str(body.get("name") or "").strip()
        if not NEW_NAME.fullmatch(name):
            raise ValueError("名称只能包含字母、数字、下划线和短横线")
        if (where / name).exists():
            raise ValueError(f"已有同名的 {name}")
        return name

    async def rename_session(request):
        """数据管理 → 重命名 a recording (its folder). Datasets it was exported
        to keep the old name as their source."""
        path = session(request)
        name = new_name(await request.json(), capture.root)
        if path.name == capture.active:
            raise ValueError("正在录制这条记录，请先停止录制")
        if path.name in busy or path.name in recomputing:
            raise ValueError("这条录制正在导出或离线重算，请等待完成")
        if any((jobs.get(path.name) or {}).get("running") for jobs in (draft_jobs, label_jobs, pose_jobs)):
            raise ValueError("这条录制有模型任务或离线重算在进行，请等待完成")
        if any(j.get("session") == path.name and j.get("running") for j in translate_jobs.values()):
            raise ValueError("这条录制正在中文转英文，请等待完成")
        upload = nas_link.upload_status()
        if upload.get("running") and upload.get("kind") == "raw" and path.name in upload.get("names", []):
            raise ValueError("这条录制正在上传到 NAS，请等待完成")
        await asyncio.to_thread(path.rename, capture.root / name)
        for jobs in (draft_jobs, label_jobs, pose_jobs):
            jobs.pop(path.name, None)
        return web.json_response({"renamed": path.name, "name": name})

    async def rename_dataset(request):
        path = dataset_root(request)
        if not path.is_dir():
            raise web.HTTPNotFound()
        name = new_name(await request.json(), path.parent)
        if export_progress.get("running") and export_progress.get("dataset") == path.name:
            raise ValueError("这个数据集正在导出，请等待完成")
        upload = nas_link.upload_status()
        if upload.get("running") and upload.get("kind") == "dataset" and path.name in upload.get("names", []):
            raise ValueError("这个数据集正在上传到 NAS，请等待完成")
        await asyncio.to_thread(path.rename, path.parent / name)
        return web.json_response({"renamed": path.name, "name": name})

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

    # The running export, for the page's progress bar (/api/export/progress).
    export_progress = {"running": False}

    async def export_status(request):
        return web.json_response(export_progress)

    async def datasets_export(request):
        if capture.active or capture.reconfiguring:
            raise ValueError("请先停止录制，再导出")
        if export_progress.get("running"):
            raise ValueError("已有导出在进行，请等它完成")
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
        # Pose frame / origin: head (each session's head IMU) or robot_base (W).
        frame = body.get("frame") or None
        done = []
        export_progress.clear()
        export_progress.update(
            running=True, dataset=output_root.name, total=len(names), index=0,
            current=names[0], fraction=0.0, started=time.time(),
        )

        def progress(index):
            def report(fraction):
                export_progress["fraction"] = (index + fraction) / len(names)
            return report

        try:
            for index, name in enumerate(names):
                export_progress.update(index=index, current=name, fraction=index / len(names))
                path = session_path(name)
                if path.name in busy or path.name in recomputing:
                    raise ValueError(f"{name} 正在导出或离线重算，请稍后重试")
                busy.add(path.name)
                try:
                    done.append(
                        await asyncio.to_thread(
                            export_to_dataset, path, output_root, views, hand_crop_m, version, progress(index), frame
                        )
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
        finally:
            export_progress.update(running=False, fraction=1.0 if len(done) == len(names) else export_progress.get("fraction", 0))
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

    # LeRobot playback on the 处理与导出 page: read-only, any v2.x / v3.0
    # dataset folder (by name under lerobot_datasets, or an absolute path).
    def lerobot_path(request):
        return lerobot_view.resolve(capture.root.parent / "lerobot_datasets", request.query.get("path"))

    lerobot_frames = lerobot_view.FrameReader()
    lerobot_previews = lerobot_view.Previews(capture.root.parent / ".lerobot_previews")

    def readable(handler):
        """Datasets come from other tools: any failure reading one is reported
        as a message, not a bare 500."""
        async def wrapped(request):
            try:
                return await handler(request)
            except web.HTTPException:
                raise
            except (ValueError, OSError) as exc:
                return web.json_response({"error": str(exc)}, status=400)
            except Exception as exc:  # noqa: BLE001 - shown to the user as text
                return web.json_response({"error": f"{type(exc).__name__}: {exc}"}, status=400)
        return wrapped

    # Folder picker for 其他路径: the host folders mounted read-only into the
    # container (LEROBOT_BROWSE_DIR, /home by default) and the output folder.
    browse_roots = [os.environ.get("LEROBOT_BROWSE_DIR", "/home"), str(capture.root.parent)]

    @readable
    async def lerobot_browse(request):
        return web.json_response(
            await asyncio.to_thread(lerobot_view.browse, request.query.get("path", ""), browse_roots)
        )

    @readable
    async def lerobot_summary(request):
        path = lerobot_path(request)
        return web.json_response(await asyncio.to_thread(lerobot_view.summary, path))

    @readable
    async def lerobot_episode(request):
        path = lerobot_path(request)
        return web.json_response(
            await asyncio.to_thread(lerobot_view.episode, path, int(request.query.get("index", 0)))
        )

    @readable
    async def lerobot_video(request):
        file = lerobot_view.video_file(lerobot_path(request), request.query.get("file"))
        return web.FileResponse(file, headers={"Content-Type": "video/mp4"})

    @readable
    async def lerobot_preview(request):
        file = lerobot_view.video_file(lerobot_path(request), request.query.get("file"))
        q = request.query
        preview = await asyncio.to_thread(
            lerobot_previews.get, file, float(q.get("from", 0)), float(q.get("to", 0)), float(q.get("fps", 30))
        )
        if q.get("prepare"):   # made ahead for the next episode; the page loads it later
            return web.json_response({"ready": True})
        return web.FileResponse(preview, headers={"Content-Type": "video/mp4", "Cache-Control": "max-age=3600"})

    @readable
    async def lerobot_frame(request):
        file = lerobot_view.video_file(lerobot_path(request), request.query.get("file"))
        body = await asyncio.to_thread(lerobot_frames.jpeg, file, float(request.query.get("t", 0)))
        return web.Response(body=body, content_type="image/jpeg", headers={"Cache-Control": "max-age=3600"})

    # ---- 数据管理: raw recordings here, LeRobot folders, the company NAS ----
    nas_link = nas.Nas(capture.root)

    async def raw_list(request):
        exported_index = await asyncio.to_thread(
            dataset_export_index, capture.root.parent / "lerobot_datasets"
        )
        busy_now = set(busy) | set(recomputing) | ({capture.active} if capture.active else set())
        rows = await asyncio.to_thread(rawdata.entries, capture.root, exported_index, busy_now)
        usage = await asyncio.to_thread(shutil.disk_usage, capture.root)
        return web.json_response({"entries": rows, "disk": {"total_bytes": usage.total, "free_bytes": usage.free}})

    async def raw_detail(request):
        return web.json_response(await asyncio.to_thread(rawdata.detail, session(request)))

    # Extra folders the LeRobot player lists datasets from (_lerobot_folders.json).
    folders_file = capture.root / "_lerobot_folders.json"

    def saved_folders():
        try:
            value = json.loads(folders_file.read_text())
        except (OSError, ValueError):
            return []
        return [str(v) for v in value if isinstance(v, str)]

    def scanned_folders():
        result = []
        for folder in saved_folders():
            try:
                result.append({"path": folder, "datasets": lerobot_view.scan(folder), "error": None})
            except (ValueError, OSError) as exc:
                result.append({"path": folder, "datasets": [], "error": str(exc)})
        return result

    async def lerobot_folders(request):
        if request.method in ("POST", "DELETE"):
            body = await request.json()
            folder = str(body.get("path") or "").strip()
            if not folder:
                raise ValueError("请填写文件夹路径")
            folders = saved_folders()
            if request.method == "POST":
                path = Path(folder).expanduser().resolve()
                if not path.is_dir():
                    raise ValueError(f"{path} 不是文件夹（采集服务看得到的路径，容器里一般在 /home 之下）")
                if str(path) not in folders:
                    folders.append(str(path))
            else:
                folders = [f for f in folders if f != folder]
            await asyncio.to_thread(write_json, folders_file, folders)
        return web.json_response(await asyncio.to_thread(scanned_folders))

    # 其他位置: datasets in the added folders get the same handling as the
    # ones under lerobot_datasets, but only inside those folders, only real
    # datasets (meta/info.json) and never an added folder itself.
    def external_dataset(value):
        path = Path(str(value or "")).expanduser().resolve()
        roots = [Path(f).resolve() for f in saved_folders()]
        if not any(r in path.parents for r in roots) and path not in roots:
            raise ValueError("只能操作“其他位置”里添加的文件夹中的数据集")
        if not (path / "meta/info.json").is_file():
            raise ValueError(f"{path} 不是 LeRobot 数据集（缺少 meta/info.json）")
        return path, path in roots

    def give_back(path):
        """The service runs as root in its container: files it rewrote in a
        dataset outside its own output folder go back to whoever owns that
        dataset's folder, so the user can keep working on them without sudo."""
        if not hasattr(os, "geteuid") or os.geteuid() != 0:
            return
        owner = path.stat()
        for folder, dirs, files in os.walk(path):
            for name in [*dirs, *files]:
                item = os.path.join(folder, name)
                try:
                    st = os.lstat(item)
                    if (st.st_uid, st.st_gid) != (owner.st_uid, owner.st_gid):
                        os.lchown(item, owner.st_uid, owner.st_gid)
                except OSError:
                    continue

    def external_detail(path):
        if (path / "meta/manifest.json").is_file():
            return {**dataset_detail(path), "path": str(path), "removable": True}
        info = lerobot_view.summary(path)
        sessions = {}
        for e in info["episodes"]:
            key = e.get("source_session") or ""
            row = sessions.setdefault(key, {"source_session": key, "episodes": 0, "frames": 0})
            row["episodes"] += 1
            row["frames"] += e["length"]
        return {
            "name": path.name, "path": str(path), "version": info["version"],
            "episode_count": info["total_episodes"], "total_frames": info["total_frames"],
            "sessions": [r for k, r in sessions.items() if k], "removable": False,
        }

    async def external_detail_handler(request):
        path, _ = external_dataset(request.query.get("path"))
        return web.json_response(await asyncio.to_thread(external_detail, path))

    async def external_rename(request):
        body = await request.json()
        path, root = external_dataset(body.get("path"))
        if root:
            raise ValueError("这是添加的文件夹本身，不能在这里重命名")
        name = new_name(body, path.parent)
        await asyncio.to_thread(path.rename, path.parent / name)
        return web.json_response({"renamed": str(path), "name": name})

    async def external_delete(request):
        body = await request.json()
        path, root = external_dataset(body.get("path"))
        if root:
            raise ValueError("这是添加的文件夹本身，不能在这里删除")
        upload = nas_link.upload_status()
        if upload.get("running") and path.name in upload.get("names", []):
            raise ValueError("这个数据集正在上传到 NAS，请等待完成")
        await asyncio.to_thread(shutil.rmtree, path)
        return web.json_response({"deleted": str(path)})

    async def external_remove_session(request):
        body = await request.json()
        path, _ = external_dataset(body.get("path"))
        session_name = str(body.get("session") or "")
        if not re.fullmatch(r"[A-Za-z0-9_-]+", session_name):
            raise ValueError("录制名不对")
        result = await asyncio.to_thread(delete_session_from_dataset, path, session_name)
        await asyncio.to_thread(give_back, path)
        return web.json_response(result)

    async def nas_settings(request):
        if request.method == "POST":
            return web.json_response(await asyncio.to_thread(nas_link.save, await request.json()))
        return web.json_response(await asyncio.to_thread(nas_link.describe))

    async def nas_test(request):
        return web.json_response(await asyncio.to_thread(nas_link.test))

    async def nas_trust(request):
        return web.json_response(await asyncio.to_thread(nas_link.forget_host_key))

    async def nas_list(request):
        return web.json_response(await asyncio.to_thread(nas_link.list, request.query.get("path", "")))

    async def nas_size(request):
        return web.json_response(await asyncio.to_thread(nas_link.size, request.query.get("path", "")))

    async def nas_mkdir(request):
        body = await request.json()
        return web.json_response(await asyncio.to_thread(nas_link.mkdir, body.get("path", "")))

    async def nas_move(request):
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(nas_link.move, body.get("paths") or [], body.get("folder", ""), body.get("name"))
        )

    async def nas_delete(request):
        body = await request.json()
        return web.json_response(
            await asyncio.to_thread(nas_link.delete, body.get("paths") or [], body.get("confirm", ""))
        )

    async def nas_present(request):
        return web.json_response(await asyncio.to_thread(nas_link.present))

    async def nas_upload(request):
        if request.method == "GET":
            return web.json_response(nas_link.upload_status())
        if request.method == "DELETE":
            return web.json_response(nas_link.cancel_upload())
        body = await request.json()
        kind, names = body.get("kind"), body.get("names") or []
        if kind not in ("raw", "dataset") or not isinstance(names, list):
            raise ValueError("上传内容不对")
        items = []
        for name in names:
            if kind == "raw":
                path = session_path(str(name))
                if capture.active == path.name:
                    raise ValueError(f"{name} 正在录制，停止后再上传")
                if path.name in busy or path.name in recomputing:
                    raise ValueError(f"{name} 正在导出或离线重算，完成后再上传")
            elif str(name).startswith("/"):  # 其他位置: a dataset by its full path
                path, _ = external_dataset(name)
                items.append((path.name, path, lerobot_view.dataset_badge(path)["version"]))
                continue
            else:
                if not re.fullmatch(r"[A-Za-z0-9_-]+", str(name)):
                    raise web.HTTPNotFound()
                path = capture.root.parent / "lerobot_datasets" / name
                if not path.is_dir():
                    raise ValueError(f"没有数据集 {name}")
                if export_progress.get("running") and export_progress.get("dataset") == name:
                    raise ValueError(f"{name} 正在导出，完成后再上传")
                badge = lerobot_view.dataset_badge(path)
                if not badge:
                    raise ValueError(f"{name} 不是 LeRobot 数据集（缺少 meta/info.json）")
                items.append((path.name, path, badge["version"]))
                continue
            items.append((path.name, path))
        folder = body.get("folder")
        folder = str(folder) if isinstance(folder, str) else None
        return web.json_response(await asyncio.to_thread(nas_link.start_upload, kind, items, folder))

    async def nas_download(request):
        """NAS folders into this host: recordings into the capture folder,
        LeRobot datasets into lerobot_datasets."""
        body = await request.json()
        kind, paths = body.get("kind"), body.get("paths") or []
        if kind not in ("raw", "dataset") or not isinstance(paths, list):
            raise ValueError("下载内容不对")
        local, marker = (
            (capture.root, "session.json") if kind == "raw"
            else (capture.root.parent / "lerobot_datasets", "meta/info.json")
        )
        local.mkdir(parents=True, exist_ok=True)
        return web.json_response(
            await asyncio.to_thread(nas_link.start_download, kind, [str(p) for p in paths], local, marker)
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

    # The output folder belongs to the host user, not to the container's
    # root: every few seconds whatever the service wrote there (recordings,
    # labels, exports, previews) is handed to the owner of the bind-mounted
    # capture.json (the host user who checked out the repository). Running
    # the service as that user is not an option: the controller sniffer needs
    # CAP_NET_RAW and the cameras / serial ports root's access.
    def output_owner():
        if not hasattr(os, "geteuid") or os.geteuid() != 0:
            return None
        override = os.environ.get("ARUCO_FILE_OWNER", "")
        if re.fullmatch(r"\d+:\d+", override):
            uid, gid = map(int, override.split(":"))
        else:
            try:
                st = Path(capture.config_path).stat()
            except OSError:
                return None
            uid, gid = st.st_uid, st.st_gid
        return None if uid == 0 else (uid, gid)

    def hand_over_outputs(owner):
        root = str(capture.root.parent)
        paths = [root]
        for folder, dirs, files in os.walk(root):
            paths.extend(os.path.join(folder, name) for name in (*dirs, *files))
        changed = 0
        for path in paths:
            try:
                st = os.lstat(path)
                if (st.st_uid, st.st_gid) != owner:
                    os.lchown(path, *owner)
                    changed += 1
            except OSError:
                continue
        return changed

    owner_tasks = set()  # the sweep, referenced so it is not collected; cancelled on cleanup

    async def keep_outputs_owned():
        owner = output_owner()
        if owner is None:
            return
        while True:
            try:
                await asyncio.to_thread(hand_over_outputs, owner)
            except Exception as exc:  # noqa: BLE001 - never stop the service for this
                print(f"[owner] {exc}", flush=True)
            await asyncio.sleep(5)

    async def startup(app):
        loop_holder["loop"] = asyncio.get_running_loop()
        owner_tasks.add(asyncio.get_running_loop().create_task(keep_outputs_owned()))
        if edge_mode:
            loop = asyncio.get_running_loop()
            capture.sources.set_on_synced(
                lambda path: loop.call_soon_threadsafe(process_synced, path)
            )
        # 遥操作 needs the robot next to this host: no link on a board setup.
        # Only a real Capture (it has the attribute, unset): tests pass stand-ins.
        elif getattr(capture, "teleop", "absent") is None:
            capture.teleop = teleop.Link(capture, on_record).start()

    async def cleanup(app):
        for task in owner_tasks:
            task.cancel()
        link = getattr(capture, "teleop", None)
        if link is not None:
            link.close()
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
            web.post("/api/devices/connection", device_connection),
            web.post("/api/edge/insight", insight),
            web.post("/api/settings", settings),
            web.get("/api/record-mode", record_mode),
            web.post("/api/record-mode", record_mode),
            web.post("/api/table-marker", table_marker_settings),
            web.post("/api/serial/{index}/command", serial_command),
            web.get("/api/serial/{index}/log", serial_log),
            web.post("/api/start", start),
            web.post("/api/stop", stop),
            web.post("/api/teleop/record", teleop_record),
            web.get("/api/teleop/status", teleop_status),
            web.get("/api/sessions", sessions),
            web.get("/api/action-table", actions),
            web.post("/api/action-table", actions),
            web.get("/api/annotation/service", annotation_service),
            web.post("/api/annotation/service", annotation_service),
            web.get("/api/sessions/{name}/wip", wip),
            web.post("/api/sessions/{name}/wip", wip),
            web.delete("/api/sessions/{name}/wip", wip),
            web.get("/api/sessions/{name}/draft", draft),
            web.get("/api/sessions/{name}/label", label),
            web.post("/api/sessions/{name}/label", label),
            web.post("/api/sessions/{name}/label/applied", label_applied),
            web.get("/api/jobs", jobs),
            web.delete("/api/jobs/{kind}/{name}", cancel_job),
            web.post("/api/annotation/translate", translate),
            web.get("/api/sessions/{name}/translations", translations),
            web.post("/api/sessions/{name}/translations", translations),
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
            web.get("/api/export/progress", export_status),
            web.get("/api/rawdata", raw_list),
            web.get("/api/rawdata/{name}", raw_detail),
            web.get("/api/lerobot/folders", lerobot_folders),
            web.post("/api/lerobot/folders", lerobot_folders),
            web.delete("/api/lerobot/folders", lerobot_folders),
            web.get("/api/nas/settings", nas_settings),
            web.post("/api/nas/settings", nas_settings),
            web.post("/api/nas/test", nas_test),
            web.post("/api/nas/trust", nas_trust),
            web.get("/api/nas/list", nas_list),
            web.get("/api/nas/size", nas_size),
            web.post("/api/nas/mkdir", nas_mkdir),
            web.post("/api/nas/move", nas_move),
            web.post("/api/nas/delete", nas_delete),
            web.get("/api/nas/present", nas_present),
            web.get("/api/nas/upload", nas_upload),
            web.post("/api/nas/upload", nas_upload),
            web.delete("/api/nas/upload", nas_upload),
            web.post("/api/nas/download", nas_download),
            web.get("/api/lerobot/external", external_detail_handler),
            web.post("/api/lerobot/external/rename", external_rename),
            web.post("/api/lerobot/external/delete", external_delete),
            web.post("/api/lerobot/external/remove-session", external_remove_session),
            web.delete("/api/sessions/{name}", delete_session),
            web.post("/api/sessions/{name}/rename", rename_session),
            web.post("/api/datasets/{name}/rename", rename_dataset),
            web.get("/api/datasets", datasets_list),
            web.get("/api/datasets/{name}", datasets_detail),
            web.post("/api/datasets/{name}/export", datasets_export),
            web.delete("/api/datasets/{name}/sessions/{session}", datasets_delete_session),
            web.delete("/api/datasets/{name}", datasets_delete),
            web.get("/api/lerobot", lerobot_summary),
            web.get("/api/lerobot/episode", lerobot_episode),
            web.get("/api/lerobot/video", lerobot_video),
            web.get("/api/lerobot/preview", lerobot_preview),
            web.get("/api/lerobot/frame", lerobot_frame),
            web.get("/api/lerobot/browse", lerobot_browse),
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
