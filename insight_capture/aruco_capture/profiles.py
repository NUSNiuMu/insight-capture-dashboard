"""The board setup's own settings for 分离式 recording.

``capture.json`` describes this host's own setup (一体式): Insight9, the USB
cameras and the encoders plugged in here. In 分离式 the devices hang off the
RDK X5 board instead, whose Insight9 publishes other topics and whose cameras
and rates differ; ``profiles/split.json`` next to capture.json holds just the
keys that differ, laid over capture.json when the recording mode is 分离式
(capture.py): nested objects merged key by key, everything else replaced.
Cube geometry and everything not listed is shared. Without the file, 分离式
uses capture.json as it is (the board then must publish the same topics).
"""

import json
from pathlib import Path


def merge(base, overlay):
    """overlay laid over base: dicts merged recursively, the rest replaced;
    keys starting with "_" (comments, labels) are left out."""
    result = dict(base)
    for key, value in overlay.items():
        if key.startswith("_"):
            continue
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = merge(result[key], value)
        else:
            result[key] = value
    return result


def split_overlay(config_path):
    """profiles/split.json next to capture.json, or {} when there is none."""
    path = Path(config_path).parent / "profiles" / "split.json"
    return json.loads(path.read_text()) if path.is_file() else {}


def label(config_path, mode):
    """What the page calls a recording mode's setup."""
    if mode == "split":
        return split_overlay(config_path).get("_label") or "分离式"
    return json.loads(Path(config_path).read_text()).get("profile_label") or "一体式（本机直连）"
