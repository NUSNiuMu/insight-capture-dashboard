"""Table-plane collision checks. Pure math on top of the arm's link points.

The table is a horizontal plane: a point ``p`` (mm, arm base frame) is at height
``h(p) = up . p`` where ``up`` is O's Z axis in that arm's base frame (``R_bo[:, 2]``), i.e. the
height above the shoulder (base origin). Each checked point must stay ``clearance`` above the
table surface ``table.height_mm``:

    clearance_i(q) = up . p_i(q) - (height_mm + margin_i)   >= 0

``margin_i`` is ``tip_clearance_mm`` for the physical fingertip (``tip``, robot.json
``tip_kine_params``; the control TCP may be a different point, e.g. nearer the hand centre) and
for the swept-fingers tool body (``fingers``), ``tool_clearance_mm`` for the other tool bodies,
``gripper_clearance_mm`` for the gripper body (tcp, tool_mid, flange) and ``link_clearance_mm``
for the thicker links (wrist, elbow).

Used in three places: the DLS step lifts targets that would put the gripper below its plane
(so it slides along the table) and never lets any point end below its plane, the vendor-IK mode
skips a target below it, and joint-space moves to the start/end pose are checked along their
whole path before they are commanded.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Protocol

import numpy as np

from .config import TableConfig

GRIPPER_POINTS = ("tip", "tcp", "tool_mid", "flange")
LINK_POINTS = ("wrist", "elbow")


class LinkKinematics(Protocol):
    def link_points(self, arm: str, joints_deg: Sequence[float]) -> Mapping[str, np.ndarray]: ...


class ToolBodies(Protocol):
    """Lowest points of mesh-sphere tool bodies (see :mod:`tj_pico_teleop.arm_collision`)."""

    names: tuple[str, ...]

    def lowest(self, arm: str, joints_deg: Sequence[float], up_base: np.ndarray) -> dict[str, float]: ...


class TablePlane:
    def __init__(self, cfg: TableConfig, up_by_arm: Mapping[str, np.ndarray], tool: ToolBodies | None = None):
        if cfg.height_mm is None:
            raise ValueError("TablePlane needs table.height_mm")
        self._up = {arm: np.asarray(up, dtype=np.float64) / np.linalg.norm(up) for arm, up in up_by_arm.items()}
        self._limit = {name: cfg.height_mm + cfg.gripper_clearance_mm for name in GRIPPER_POINTS}
        self._limit["tip"] = cfg.height_mm + cfg.tip_clearance_mm
        self._limit.update({name: cfg.height_mm + cfg.link_clearance_mm for name in LINK_POINTS})
        self._points = tuple(self._limit)
        # Tool bodies (gripper, swept fingers, camera bracket): their lowest sphere surface point.
        self._tool = tool
        if tool is not None:
            self._limit.update({name: cfg.height_mm + cfg.tool_clearance_mm for name in tool.names})
            if "fingers" in tool.names:  # the swept fingers end at the fingertip: same limit as tip
                self._limit["fingers"] = cfg.height_mm + cfg.tip_clearance_mm
        self.height_mm = cfg.height_mm

    @property
    def points(self) -> tuple[str, ...]:
        """The link points (:meth:`MarvinKinematics.link_points` names); tool bodies not included."""
        return self._points

    def up(self, arm: str) -> np.ndarray:
        """O's Z (up) axis in ``arm``'s base frame (unit)."""
        return self._up[arm].copy()

    def limit(self, name: str) -> float:
        """Height (mm above the shoulder) that point ``name`` must stay at or above."""
        return self._limit[name]

    def heights(self, kin: LinkKinematics, arm: str, joints_deg: Sequence[float]) -> dict[str, float]:
        """Height (mm) of each checked point above the shoulder, along O's Z (for a tool body:
        its lowest point)."""
        points = kin.link_points(arm, joints_deg)
        heights = {name: float(self._up[arm] @ points[name]) for name in self._points}
        if self._tool is not None:
            heights.update(self._tool.lowest(arm, joints_deg, self._up[arm]))
        return heights

    def clearances(self, kin: LinkKinematics, arm: str, joints_deg: Sequence[float]) -> dict[str, float]:
        """Per point: height above its limit plane (mm). Negative = too low."""
        return {name: h - self._limit[name] for name, h in self.heights(kin, arm, joints_deg).items()}

    def path_violation(
        self, kin: LinkKinematics, arm: str, start_deg: Sequence[float], end_deg: Sequence[float], samples: int = 41
    ) -> tuple[str, float, float] | None:
        """First violation along the joint-space straight line start -> end, as
        ``(point, clearance_mm, fraction_along_path)``, or None if the whole path is clear.
        A path that starts below the table is accepted as long as it never gets lower."""
        start = np.asarray(start_deg, dtype=np.float64)
        end = np.asarray(end_deg, dtype=np.float64)
        floor = min(0.0, min(self.clearances(kin, arm, start).values()))
        for t in np.linspace(0.0, 1.0, samples):
            clear = self.clearances(kin, arm, start + t * (end - start))
            name = min(clear, key=clear.get)
            if clear[name] < floor - 0.5:
                return name, clear[name], float(t)
        return None
