"""Imports the vendor MARVIN SDK modules (``fx_robot`` / ``fx_kine``).

By default the SDK bundled in :mod:`tj_marvin.sdk` is used; pass ``sdk_dir`` to load a
different vendor ``SDK_PYTHON`` checkout instead (e.g. to try a newer SDK release).
"""

from __future__ import annotations

import importlib
from pathlib import Path
import sys

from .sdk import SDK_DIR


def _prepare_sdk_path(sdk_dir: str | Path | None, required_file: str) -> Path:
    sdk_path = SDK_DIR if sdk_dir is None else Path(sdk_dir).expanduser().resolve()
    if not (sdk_path / required_file).is_file():
        raise FileNotFoundError(f"MARVIN SDK not found under {sdk_path}: missing {required_file}")
    sdk_path_str = str(sdk_path)
    if sdk_path_str not in sys.path:
        # The vendor modules are written as top-level modules (``import fx_robot``).
        sys.path.insert(0, sdk_path_str)
    return sdk_path


def load_marvin_sdk(sdk_dir: str | Path | None = None):
    """Return the vendor ``(Marvin_Robot, DCSS)`` classes from ``fx_robot``."""
    sdk_path = _prepare_sdk_path(sdk_dir, "fx_robot.py")
    try:
        fx_robot = importlib.import_module("fx_robot")
    except ImportError as exc:
        raise ImportError(
            f"Failed to import fx_robot from {sdk_path}; confirm libMarvinSDK.so for this platform "
            "is present alongside fx_robot.py"
        ) from exc
    try:
        return fx_robot.Marvin_Robot, fx_robot.DCSS
    except AttributeError as exc:
        raise ImportError(f"fx_robot at {sdk_path} does not expose Marvin_Robot/DCSS") from exc


def load_marvin_kine(sdk_dir: str | Path | None = None):
    """Return the vendor ``(Marvin_Kine, FX_InvKineSolvePara)`` classes from ``fx_kine``."""
    sdk_path = _prepare_sdk_path(sdk_dir, "fx_kine.py")
    try:
        fx_kine = importlib.import_module("fx_kine")
    except ImportError as exc:
        raise ImportError(
            f"Failed to import fx_kine from {sdk_path}; confirm libKine.so for this platform "
            "is present alongside fx_kine.py"
        ) from exc
    try:
        return fx_kine.Marvin_Kine, fx_kine.FX_InvKineSolvePara
    except AttributeError as exc:
        raise ImportError(f"fx_kine at {sdk_path} does not expose Marvin_Kine/FX_InvKineSolvePara") from exc
