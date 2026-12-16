#!/usr/bin/env python3
"""Convert installed Release configuration once; runtime uses the current schema."""

import argparse
from copy import deepcopy
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shutil


def migrate(root: Path, templates: Path, *, check=False) -> dict:
    config = root / "config"
    backup = config / (".upgrade-backup-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    pending = {}

    def read(path, default):
        try:
            value = json.loads(path.read_text())
            if isinstance(value, dict):
                return value
            raise ValueError("expected a JSON object")
        except FileNotFoundError:
            if path.is_symlink():
                raise ValueError(f"Broken configuration link: {path}")
            return deepcopy(default)
        except (ValueError, OSError) as exc:
            raise ValueError(f"Cannot migrate {path}: {exc}. Repair the file before retrying.") from exc

    def publish(path, content):
        previous = path.stat() if path.exists() else None
        if previous:
            saved = backup / path.relative_to(root)
            saved.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, saved)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name("." + path.name + ".upgrade")
        temporary.write_text(content)
        if previous:
            os.chmod(temporary, previous.st_mode & 0o777)
        if os.geteuid() == 0:
            owner = previous or root.stat()
            os.chown(temporary, owner.st_uid, owner.st_gid)
        temporary.replace(path)

    def write(path, value):
        if path in pending or read(path, None) != value:
            pending[path] = json.dumps(value, ensure_ascii=False, indent=2) + "\n"

    def migrate_camera_defaults(path, settings):
        if not settings:
            return
        if settings.get("ros_domain_id", 0) in (0, 20):
            settings["ros_domain_id"] = 0
            for camera in settings.get("cameras", []):
                if camera.get("ros_domain_id") == 20:
                    camera["ros_domain_id"] = 0
        for section in ("clock_sync", "distributed_recording"):
            clocks = settings.get(section)
            if isinstance(clocks, dict):
                for key in ("max_clock_bound_ms", "max_pairwise_clock_bound_ms"):
                    if clocks.get(key) == 10:
                        clocks[key] = 20
        write(path, settings)

    def fill(default, current):
        result = deepcopy(default)
        if not isinstance(current, dict):
            return result
        for key, value in current.items():
            result[key] = fill(result[key], value) if isinstance(value, dict) and isinstance(result.get(key), dict) else value
        return result

    cameras = read(config / "cameras.json", {})
    head = next((c for c in cameras.get("cameras", []) if c.get("teleop_role") == "head"), {})
    profile = "jetson-nx-egohalo" if "ego" in str(head.get("name", "")).lower() or cameras.get("egohalo_rectification") else "jetson-nx"
    marker = config / ".device"
    saved_profile = marker.read_text().strip() if marker.is_file() else ""
    if profile == "jetson-nx-egohalo" and saved_profile in {
            "jetson-nx-egohalo-insight1", "jetson-nx-egohalo-uvc"}:
        selected_profile = saved_profile
    else:
        selected_profile = profile
    defaults = read(templates / "devices" / profile / "cameras.json", {})
    legacy = not cameras.get("mapping")
    if legacy:
        upgraded = deepcopy(defaults)
        for key in ("ros_domain_id", "camera_dds_type", "dashboard"):
            if key in cameras:
                upgraded[key] = fill(upgraded[key], cameras[key]) if isinstance(upgraded[key], dict) else cameras[key]
        old = {c["name"]: c for c in cameras.get("cameras", [])}
        routing = {"dashboard_pose_stream", "record_topics", "dashboard_streams"}
        for camera in upgraded["cameras"]:
            site = old.get(camera["name"], {})
            for key in (set(camera) | {"avatar_scale", "avatar_offset_xyz", "avatar_rotation_deg_xyz"}) - routing:
                if key in site:
                    camera[key] = site[key]
            model = camera.get("avatar_model", "")
            camera["avatar_model"] = model.replace("iron-man_helmet_mk3_clean.glb", "iron-man_helmet_mk3_optimized.glb")
        cameras = upgraded
        write(config / "cameras.json", cameras)
    migrate_camera_defaults(config / "cameras.json", cameras)
    for template in (templates / "devices").glob("*/cameras.json"):
        installed = config / template.relative_to(templates)
        if installed.is_file():
            migrate_camera_defaults(installed, read(installed, {}))
    env = root / ".env"
    if cameras.get("ros_domain_id") == 0 and env.is_file():
        content = env.read_text()
        updated = re.sub(r'''(?m)^([ \t]*(?:export[ \t]+)?ROS_DOMAIN_ID[ \t]*=[ \t]*)(?:20|"20"|'20')(?=[ \t]*(?:#|$))''',
                         r"\g<1>0", content)
        if updated != content:
            pending[env] = updated
    if profile == 'jetson-nx-egohalo':
        relay_addresses = sorted({camera['relay_host_address'] for camera in cameras['cameras']
                                  if camera.get('relay_host_address')})
        transport = cameras.get('ros_transport', {})
        excluded = transport.get('exclude_host_addresses', [])
        remaining = [address for address in excluded if address not in relay_addresses]
        if remaining != excluded:
            if remaining:
                transport['exclude_host_addresses'] = remaining
            else:
                transport.pop('exclude_host_addresses')
            if not transport:
                transport['camera_usb_only'] = True
            write(config / 'cameras.json', cameras)
    if selected_profile == "jetson-nx-egohalo-insight1" and cameras.get("ros_domain_id") == 0:
        dual = read(templates / "devices" / selected_profile / "cameras.json", {})
        wrists = {camera["name"]: camera for camera in dual.get("cameras", [])
                  if camera.get("wrist_fisheye_vio")}
        for camera in cameras["cameras"]:
            wrist = wrists.get(camera.get("name"))
            streams = camera.get("dashboard_streams", [])
            if (wrist is None or camera.get("namespace") != wrist["namespace"]
                    or not streams or streams[0].get("type") != "compressed"
                    or not streams[0].get("camera_info_topic")):
                continue
            if not camera.get("dashboard_pose_stream") and "wrist_fisheye_vio" not in camera:
                for key in ("wrist_fisheye_vio", "dashboard_pose_stream", "dashboard_cov_stream"):
                    camera[key] = wrist[key]
                status = wrist["dashboard_pose_stream"].removesuffix("/pose") + "/status"
                topics = camera.setdefault("record_topics", [])
                if status not in topics:
                    topics.append(status)
            right = wrist.get("wrist_motion_right")
            if (camera.get("wrist_fisheye_vio") and right
                    and streams[0].get("topic") == wrist["dashboard_streams"][0]["topic"]
                    and all(topic in camera.get("record_topics", []) for topic in right.values())):
                camera.setdefault("wrist_motion_right", right)
        write(config / "cameras.json", cameras)
    if profile == 'jetson-nx' and cameras.get('clock_sync', {}).get('enabled'):
        cameras['ros_transport'] = {'camera_usb_only': True}
        clocks = cameras['clock_sync']
        clocks['discover_usb'] = True
        clocks['continuous_camera_clock'] = True
        for device in clocks.get('clock_devices', []):
            for key in ('host', 'ntp_server', 'method', 'ssh_identity',
                        'ssh_host_key_alias', 'max_clock_bound_ms', 'max_ntp_rtt_ms'):
                device.pop(key, None)
        write(config / 'cameras.json', cameras)
    runtime_defaults = read(templates / "devices" / profile / "runtime.json", {})
    runtime_path = config / "runtime.json"
    old_runtime = read(runtime_path if runtime_path.exists() else config / "post_processing.json", {})
    runtime = {key: fill(value, old_runtime.get(key, {})) if isinstance(value, dict) else old_runtime.get(key, value)
               for key, value in runtime_defaults.items()}
    runtime["capture_session"].pop("task", None)
    write(config / "runtime.json", runtime)
    tasks = read(config / "capture_tasks.json", read(templates / "capture_tasks.json", {}))
    results = Path(runtime["results_dir"])
    project = Path("/workspaces/insight_capture")
    if results.is_relative_to(project):
        results = root / results.relative_to(project)
    sessions = (results if results.is_absolute() else root / results) / "sessions"
    active = read(sessions / "active_session.json", {})
    task_id = str(active.get("task_id") or "")
    if task_id:
        if not any(t.get("id", t.get("task_id")) == task_id for t in tasks.get("tasks", [])):
            tasks.setdefault("tasks", []).append(dict(id=task_id, name=task_id,
                instruction=f"Capture {task_id}", capture_profile="capture"))
        previous = str(active.get("session_id") or task_id)
        if previous != task_id and Path(previous).name == previous:
            source, destination = sessions / previous, sessions / task_id
            known = {read(p, {}).get("bag_path") for p in (destination / "takes").glob("take_*.json")}
            next_id = max((int(p.stem.split("_")[-1]) for p in (destination / "takes").glob("take_*.json")), default=0) + 1
            for path in sorted((source / "takes").glob("take_*.json")):
                take = read(path, {})
                if not take or take.get("bag_path") and take["bag_path"] in known:
                    continue
                take.update(session_id=task_id, take_id=next_id)
                write(destination / "takes" / f"take_{next_id:04d}.json", take)
                known.add(take.get("bag_path"))
                next_id += 1
            metadata = read(source / "session.json", {})
            if metadata and not (destination / "session.json").exists():
                metadata["session_id"] = task_id
                write(destination / "session.json", metadata)
            active["session_id"] = task_id
            write(sessions / "active_session.json", active)
    for task in tasks.get("tasks", []):
        task.pop("speech_name", None)
        task.pop("voice_aliases", None)
    for path in sessions.glob("*/task.json"):
        task = read(path, {})
        if "speech_name" in task or "voice_aliases" in task:
            task.pop("speech_name", None)
            task.pop("voice_aliases", None)
            write(path, task)
    write(config / "capture_tasks.json", tasks)
    if not marker.exists() or saved_profile != selected_profile:
        pending[marker] = selected_profile + "\n"
    # Finish reading and validating every input before publishing the first change.
    changed = [str(path.relative_to(root)) for path in pending]
    if not check:
        for path, content in pending.items():
            publish(path, content)
    return {"profile": selected_profile, "changed": changed, "warnings": [],
            "backup": str(backup) if backup.exists() else None}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--check", action="store_true", help="Validate migration without writing files")
    parser.add_argument("--templates", type=Path, default=Path(__file__).resolve().parents[1] / "config")
    args = parser.parse_args()
    print(json.dumps(migrate(args.root.resolve(), args.templates.resolve(), check=args.check), ensure_ascii=False, indent=2))
