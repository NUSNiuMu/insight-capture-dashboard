"""Device setups (设备) the page switches between.

``capture.json`` describes this host's own setup: Insight9, the USB cameras
and the encoders plugged in here, read through ROS / V4L2 (profile
``local``). Each ``profiles/<id>.json`` next to it describes another setup
as the keys that differ from capture.json, laid over it at start (nested
objects merged key by key, everything else replaced); e.g. ``rdk_x5``: the
devices hang off an RDK X5 board that records them (``edge``), with its own
Insight9 topics and cameras. Cube geometry and everything else not listed
is shared.

The choice is kept in ``<output>/_profile.json``; device bindings and page
settings are kept per setup (``_devices.json`` for ``local``,
``_devices.<id>.json`` for the others), so switching back finds its own.
Switching restarts the service: the device layer (ROS or the board link) is
chosen once at start.
"""

import json
import re
from pathlib import Path

LOCAL = "local"
LOCAL_LABEL = "本机直连"


def _profile_dir(config_path):
    return Path(config_path).parent / "profiles"


def merge(base, overlay):
    """overlay laid over base: dicts merged recursively, the rest replaced."""
    result = dict(base)
    for key, value in overlay.items():
        if key.startswith("_"):
            continue
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = merge(result[key], value)
        else:
            result[key] = value
    return result


def available(config_path):
    """[{"id", "label", "edge"}] of the setups this config offers, local first."""
    base = json.loads(Path(config_path).read_text())
    found = [{"id": LOCAL, "label": base.get("profile_label") or LOCAL_LABEL, "edge": bool(base.get("edge"))}]
    folder = _profile_dir(config_path)
    for file in sorted(folder.glob("*.json")) if folder.is_dir() else []:
        if not re.fullmatch(r"[A-Za-z0-9_-]+", file.stem) or file.stem == LOCAL:
            continue
        overlay = json.loads(file.read_text())
        found.append({"id": file.stem, "label": overlay.get("_label") or file.stem,
                      "edge": bool(merge(base, overlay).get("edge"))})
    return found


def selected(output, config_path):
    """The setup chosen on the page (local when none, or no longer offered)."""
    try:
        choice = json.loads((Path(output) / "_profile.json").read_text()).get("profile")
    except (OSError, ValueError, AttributeError):
        choice = None
    return choice if any(p["id"] == choice for p in available(config_path)) else LOCAL


def select(output, config_path, profile):
    if not any(p["id"] == profile for p in available(config_path)):
        raise ValueError(f"没有设备配置 {profile}")
    target = Path(output) / "_profile.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(".tmp")
    temporary.write_text(json.dumps({"profile": profile}))
    temporary.replace(target)


def load(config_path, profile=LOCAL):
    """capture.json with the setup's overlay laid over it."""
    config = json.loads(Path(config_path).read_text())
    if profile != LOCAL:
        config = merge(config, json.loads((_profile_dir(config_path) / f"{profile}.json").read_text()))
    config["device_profile"] = profile
    return config


def devices_file(output, profile):
    """Where the page's device bindings and settings for this setup live."""
    return Path(output) / ("_devices.json" if profile == LOCAL else f"_devices.{profile}.json")
