"""Runtime configuration loading and recording storage helpers."""

import json
import os
from pathlib import Path
import re
import subprocess
import time
from typing import Dict, Optional

DEFAULT_RUNTIME_CONFIG = {
    "rosbag_dir": "rosbags",
    "results_dir": "outputs/results",
    "max_cache_size": 1073741824,
    "record_topics": [],
    "capture_session": {
        "operator": "unknown",
    },
    "preflight": {
        "camera_stale_sec": 2.0,
        "pose_stale_sec": 2.0,
        "minimum_free_gb": 5.0,
        "require_primary_storage": False,
        "require_mapping": True,
        "require_localization": True,
    },
    "active_qc": {
        "sustain_sec": 3.0,
        "camera_stale_sec": 2.0,
        "minimum_free_gb": 2.0,
    },
}


def valid_recording_subdirectory(value: str) -> bool:
    return re.fullmatch(r"[0-9A-Za-z_-]+|[\w-]+~[0-9a-f]{16}", value) is not None


def is_task_directory(name: str) -> bool:
    return "~" in name and valid_recording_subdirectory(name)


def validate_recording_tree(target: Path) -> None:
    """Old clients could place an unrelated recording inside a bag."""
    def inaccessible(error):
        raise RuntimeError("无法核对录制目录内容，不能删除。") from error

    for directory, dirs, files in os.walk(target, onerror=inaccessible, followlinks=False):
        folder = Path(directory)
        if folder.is_mount() or any((folder / name).is_mount() for name in dirs):
            raise RuntimeError("录制目录包含挂载点，不能删除。")
        nested_task = "_distributed" in dirs or any(is_task_directory(name) for name in dirs)
        nested_bag = folder != target and (
            "metadata.yaml" in files or any(name.endswith(".mcap") for name in files)
        )
        if nested_task or nested_bag:
            raise RuntimeError("目录内还有其他录制，请先核对保存位置，不能删除。")


def saved_recordings(directory: Path):
    """Yield saved participant pairs belonging to this destination."""
    if directory.resolve() != directory:
        return
    for path in directory.glob("*.json"):
        if path.is_symlink() or not path.is_file():
            continue
        try:
            session = json.loads(path.read_text())
        except (FileNotFoundError, ValueError):
            continue
        if not isinstance(session, dict) or not session.get("local_saved") or not session.get("remote_saved"):
            continue
        # Ignore stale copies whose recorded paths point to a different drive.
        sid = path.stem
        if (session.get("session_id") != sid or session.get("manifest_path") != str(path)
                or session.get("jetson_path") != str(directory / (sid + "_jetson"))
                or session.get("ego_copy_path") != str(directory / (sid + "_ego"))
                or not isinstance(session.get("created_at_epoch_s"), (int, float))
                or not isinstance(session.get("output_path"), str)):
            continue
        output = Path(session["output_path"])
        if directory.parent in output.parents and output.resolve() == output:
            yield session


def require_available_output(root: Path, target: Path) -> None:
    if target.exists() or target.is_symlink():
        raise RuntimeError("录制输出已存在，请更换录制名称：" + str(target))
    # A saved pair reserves its final output before manual merge, even when
    # the next capture switches to a local-only recording profile.
    pairs = root / "_distributed"
    if target.parent != pairs and any(item["output_path"] == str(target) for item in saved_recordings(pairs)):
        raise RuntimeError("已有双端录制使用该名称，请更换录制名称：" + str(target))


def load_runtime_config(config_path: Path) -> Dict:
    with config_path.open("r", encoding="utf-8") as f:
        payload = json.load(f)
    merged = dict(DEFAULT_RUNTIME_CONFIG)
    merged.update(payload)
    return merged


def probe_recording_root(root: Path) -> Optional[str]:
    """Return an error when the recording staging directory is not durable."""
    staging_root = root / "_staging"
    probe_path = staging_root / (
        f".storage-probe-{os.getpid()}-{time.monotonic_ns()}"
    )
    fd: Optional[int] = None
    try:
        staging_root.mkdir(parents=True, exist_ok=True)
        # A stale bind mount can still satisfy findmnt and stat(root), while
        # directory lookup or writes below it fail with EIO after USB removal.
        with os.scandir(staging_root):
            pass
        fd = os.open(probe_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        os.write(fd, b"recording-storage-probe\n")
        os.fsync(fd)
        os.close(fd)
        fd = None
        probe_path.unlink()
    except OSError as exc:
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            probe_path.unlink(missing_ok=True)
        except OSError:
            pass
        return f"{type(exc).__name__}: {exc}"
    return None


def _matches_storage_device(primary: Path, required: str, mounted: str) -> bool:
    if not required:
        return True
    device_id = os.environ.get("INSIGHT_ROSBAG_DEVICE_ID", "").strip()
    try:
        # Older host stat implementations emitted "?" for the unsupported %r.
        if device_id and device_id != "?":
            # The host passes the block device's st_rdev. The bind mount exposes
            # the same number as st_dev even without the host's /dev symlinks.
            return str(primary.stat().st_dev) == device_id
        device = mounted.partition("[")[0]
        return bool(device) and (device == required or os.path.samefile(required, device))
    except OSError:
        return False


def resolve_recording_root(primary: Path, project_root: Path):
    """Select the configured drive or an explicit NVMe fallback."""
    primary = primary.resolve()
    required_source = os.environ.get("INSIGHT_ROSBAG_REQUIRED_SOURCE", "").strip()
    mounted_source = ""
    if required_source:
        try:
            mounted_source = subprocess.run(
                ["findmnt", "-no", "SOURCE", "--target", str(primary)],
                check=True,
                capture_output=True,
                text=True,
                timeout=3.0,
            ).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            mounted_source = ""

    source_matches = _matches_storage_device(primary, required_source, mounted_source)
    primary_error = probe_recording_root(primary) if source_matches else None
    fallback = not source_matches or primary_error is not None
    active = primary
    fallback_reason = None
    if not source_matches:
        fallback_reason = (
            f"required source {required_source} does not match "
            f"{mounted_source or 'an unmounted path'}"
        )
    elif primary_error:
        fallback_reason = f"primary storage probe failed: {primary_error}"
    if fallback:
        fallback_value = os.environ.get("INSIGHT_ROSBAG_FALLBACK_DIR", "").strip() or "rosbags"
        active = Path(fallback_value)
        if not active.is_absolute():
            active = project_root / active
        active = active.resolve()
        fallback_error = probe_recording_root(active)
        if fallback_error:
            raise RuntimeError(
                f"Recording storage unavailable ({fallback_reason}); "
                f"fallback probe failed: {fallback_error}"
            )
    return active, {
        "configured_path": str(primary),
        "active_path": str(active),
        "required_source": required_source or None,
        "mounted_source": mounted_source or None,
        "using_fallback": fallback,
        "fallback_reason": fallback_reason,
    }
