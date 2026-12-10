"""The config types the copied TJ modules use (TJ_teleoperation_pico keeps them
in tj_marvin.config / tj_pico_teleop.config, with much more that is not needed
here)."""

from __future__ import annotations

from dataclasses import dataclass

VALID_ARMS = ("left", "right")


@dataclass(frozen=True)
class TableConfig:
    """Table plane for collision checks (see :mod:`.collision`): ``height_mm`` is
    the table surface along W's z, measured from the arm base origins."""

    enabled: bool = False
    height_mm: float | None = None
    tip_clearance_mm: float = 5.0
    gripper_clearance_mm: float = 30.0
    link_clearance_mm: float = 60.0
    tool_clearance_mm: float = 5.0


@dataclass(frozen=True)
class Obstacle:
    """A fixed box in W (mm), e.g. the torso column."""

    name: str
    min_mm: tuple[float, float, float]
    max_mm: tuple[float, float, float]
