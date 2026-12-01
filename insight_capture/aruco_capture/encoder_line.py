"""The gripper encoders' serial line protocol (MT6701 + ESP32 firmware).

One JSON object per line:
    {"raw": 1234, "angle_degree": 12.34, "opening_mm": 56.78}   width reading
    {"raw": 1234, "angle_degree": 12.34}                        calibration mode
    {"left": 1234, "right": 5678}                               older two-hand form
    {"info": "..."} / {"error": "..."}                          firmware status

Shared by sources.py (local mode, and edge.py's live view through it) and
edge_agent.py, which records the widths on the RDK X5, so both turn a line
into the same gripper sample. Standard library only (the board has no copy of
the package).
"""

import json
import math

# What parse() raises for a malformed line; callers report it as
# "串口格式错误: <message>".
ERRORS = (ValueError, TypeError, AttributeError)


def parse(item, line):
    """One line from the serial port configured as `item` (capture.json
    "serial" entry: hands, and per hand scale_m / offset_m / max_width_m).

    Returns (kind, value):
      "info"   value = the line's dict (firmware info, for the serial log)
      "error"  value = the line's dict (firmware error)
      "angle"  value = {"angle_degree", "raw"} (calibration mode reading)
      "widths" value = [(arm, sample), ...], sample = {"raw", "width_m", "valid"}:
               the payload Capture records as a "gripper" row
    Raises one of ERRORS for a malformed line."""
    values = json.loads(line)
    if not isinstance(values, dict):
        raise ValueError("串口须输出 JSON 对象")
    if "info" in values:
        return "info", values
    if "error" in values:
        return "error", values
    if "angle_degree" in values and "opening_mm" not in values:
        return "angle", {"angle_degree": values["angle_degree"], "raw": values.get("raw")}
    hands = item.get("hands", "both")
    if "left" in values or "right" in values:
        readings = {
            arm: float(values[arm])
            for arm in ("left", "right")
            if arm in values and hands in (arm, "both")
        }
    elif "opening_mm" in values:
        if hands not in ("left", "right"):
            raise ValueError("单通道编码器须在 hands 中指定 left 或 right")
        readings = {hands: float(values["opening_mm"]) / 1000.0}
    else:
        raise ValueError("缺少 left/right 或 opening_mm 字段")
    samples = []
    for arm, raw in readings.items():
        calibration = item.get(arm, {})
        width = raw * calibration.get("scale_m", 1) + calibration.get("offset_m", 0)
        valid = bool(math.isfinite(width) and 0 <= width <= calibration.get("max_width_m", 0.1))
        samples.append(
            (
                arm,
                {
                    "raw": raw if math.isfinite(raw) else None,
                    "width_m": width if valid else None,
                    "valid": valid,
                },
            )
        )
    if not samples:
        raise ValueError("未收到所选 left/right 编码器通道")
    return "widths", samples
