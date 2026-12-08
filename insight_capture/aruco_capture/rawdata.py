"""The recordings kept on this host (raw data) for the 数据管理 page: one row
each with its size on disk, and the details of one (settings it was
recorded with, quality summary, files)."""

import json
import os
from pathlib import Path


def folder_size(path):
    """Bytes in ``path`` and below (symlinks not followed)."""
    total = 0
    stack = [Path(path)]
    while stack:
        try:
            with os.scandir(stack.pop()) as entries:
                for entry in entries:
                    try:
                        if entry.is_dir(follow_symlinks=False):
                            stack.append(Path(entry.path))
                        elif entry.is_file(follow_symlinks=False):
                            total += entry.stat(follow_symlinks=False).st_size
                    except OSError:
                        continue
        except OSError:
            continue
    return total


def _json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def entries(root, exported_index=None, busy=()):
    """Every recording under ``root`` (folders with a session.json), newest first."""
    exported_index = exported_index or {}
    rows = []
    for session_file in Path(root).glob("[!.]*/session.json"):  # not .<name>.part downloads
        folder = session_file.parent
        value = _json(session_file) or {}
        config = value.get("config") or {}
        segments = _json(folder / "segments.json") or []
        rows.append({
            "name": folder.name,
            "started_unix_ns": value.get("started_unix_ns"),
            "duration_s": value.get("duration_s") or 0,
            "status": value.get("status", "?"),
            "fps": config.get("fps"),
            "cameras": len(config.get("rgb") or []) + 1,
            "capture_mode": value.get("capture_mode") or config.get("capture_mode") or "umi",
            "segment_count": len(segments) if isinstance(segments, list) else 0,
            "exported_to": exported_index.get(folder.name, []),
            "size": folder_size(folder),
            "busy": folder.name in busy,
            "_order": value.get("started_unix_ns") or int(session_file.stat().st_mtime * 1e9),
        })
    rows.sort(key=lambda r: r.pop("_order"), reverse=True)
    return rows


def detail(folder):
    """Settings, quality summary and files of one recording."""
    folder = Path(folder)
    value = _json(folder / "session.json")
    if value is None:
        raise ValueError(f"{folder.name} 不是录制（缺少 session.json）")
    config = value.get("config") or {}
    head = config.get("head") or {}
    quality = _json(folder / "quality.json") or {}
    files = []
    for path in sorted(folder.rglob("*")):
        if path.is_file() and not path.is_symlink():
            files.append({"name": str(path.relative_to(folder)), "size": path.stat().st_size})
    files.sort(key=lambda f: -f["size"])
    tracking = value.get("tracking") or config.get("tracking")
    params = {
        "开始时间(ns)": value.get("started_unix_ns"),
        "时长(s)": round(value.get("duration_s") or 0, 2),
        "状态": value.get("status"),
        "采样频率(Hz)": config.get("fps"),
        "采集方式": "遥操作" if (value.get("capture_mode") or config.get("capture_mode")) == "teleop" else "手持 UMI",
        "录制方式": "分离式" if value.get("edge") or config.get("edge") else "一体式",
        "定位": {"rgb": "RGB 彩色", "stereo": "红外双目"}.get(tracking, tracking) if tracking else None,
        "使用 VIO": config.get("vio_enabled", True),
        "头部相机话题": head.get("image_topic"),
        "腕部相机": ", ".join(x.get("name", "?") for x in config.get("rgb") or []),
        "编码器": ", ".join(str(x.get("name") or x.get("device") or "?") for x in config.get("serial") or []),
        "同步容差(ms)": config.get("sync_tolerance_ms"),
        "腕部相机落盘": "仅最接近头部帧的一帧" if value.get("rgb_record") == "head" else "全部帧",
        "队列丢帧": sum((value.get("queue_drops") or {}).values()) if isinstance(value.get("queue_drops"), dict) else None,
        "期望帧数": quality.get("expected_frames"),
        "错误": value.get("error"),
    }
    ratios = quality.get("valid_ratios") or {}
    return {
        "name": folder.name,
        "params": {k: v for k, v in params.items() if v not in (None, "")},
        "valid_ratios": {k: v for k, v in ratios.items() if isinstance(v, (int, float))},
        "files": files,
        "size": sum(f["size"] for f in files),
    }
