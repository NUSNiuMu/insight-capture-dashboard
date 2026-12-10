"""Offline reachability check: could the TJ MARVIN arms reproduce a recording?

Every synchronized frame of a session (the same rows the dataset export
writes) is put in the robot base frame W, each fingertip pose is handed to the
vendor IK of that arm, and the solution is checked the way TJ_teleoperation_pico
checks its own commands (the code and robot parameters are a copy of it, see
:mod:`insight_capture.tj_marvin`):

1. ``pose_invalid``: no valid pose for that hand at that frame;
2. ``gripper``: width outside the gripper's range (0-0.092 m);
3. ``reach`` / ``ik`` / ``limit`` / ``j67``: out of the arm's workspace, no
   IK solution otherwise, a joint past its limit, or
   joints 6/7 inside their interference zone (the vendor IK seeded with the
   previous frame's solution: only the closest solution counts, as in teleop);
4. ``table``: a fingertip, gripper, tool body, wrist or elbow below its plane
   above the table;
5. ``torso`` / ``arm`` / ``self``: a sphere-model collision with the torso
   column, the other arm, or the arm's own links, closer than the margin;
6. ``jump`` / ``singular``: a joint moving faster than the safety limit
   between frames, even after searching the arm angle for the closest
   solution; ``singular`` when joint 2 or 6 is near 0 (the shoulder / wrist
   singularity, where the vendor IK has no continuous solution).

Two parameter sets, both saved with every result:

* robot body parameters (:func:`body_params`): defaults from the copied TJ
  configs (robot.json, teleop.json, ccs_m6_40.MvKDCfg); any key can be
  overridden;
* dataset transform: a translation (dx, dy, dz) in W added to both hands'
  trajectories (as if the person had stood a little elsewhere), optionally
  searched for the best reachable ratio. dz can instead come from the table
  (:func:`table_alignment`): the recording's table height, read off the
  fingertips' lowest positions, is put on the robot's table plane; a search
  then only moves x and y (the default with --search).

Poses come from the export's own frame chain (dataset.export_frame with the
head origin, then its session W_from_frame): teleop recordings are the
robot's own fingertips, hand-held ones are placed by the head IMU on the
gimbal (pan 0).

Command line (one JSON summary per session, a sidecar reachability.json in
the session folder with --write)::

    python3 -m insight_capture.aruco_capture.reachability SESSION [SESSION ...]
        [--translate DX DY DZ] [--z given|table|search] [--search 0.4 0.02]
        [--params overrides.json] [--write]
"""

import argparse
import copy
import json
import sys
import time
from pathlib import Path

import numpy as np

from insight_capture.tj_marvin.arm_collision import ArmCollisionModel, ToolTableBodies
from insight_capture.tj_marvin.collision import TablePlane
from insight_capture.tj_marvin.config import Obstacle, TableConfig
from insight_capture.tj_marvin.joint_limits import j67_within_limit
from insight_capture.tj_marvin.kinematics import MarvinKinematics
from insight_capture.tj_marvin._native import suppress_native_stdout

SIDES = ("left", "right")
TJ = Path(__file__).resolve().parent.parent / "tj_marvin"
REASONS = ("pose_invalid", "gripper", "reach", "ik", "limit", "j67", "table", "torso", "arm", "self", "jump", "singular")
SIDECAR = "reachability.json"
VERSION = 2
Z_MODES = ("given", "table", "search")
# Low percentile of the fingertip heights taken as the table (table_alignment).
TABLE_PERCENTILE = 2.0
# An IK solution counts only if its FK is this close to the target.
FK_TOLERANCE_MM = 1.0
FK_TOLERANCE_COS = float(np.cos(np.radians(0.1)))


def _xyzabc(values):
    """4x4 of vendor tool parameters XYZ (mm) + ABC (deg). TJ's tool and tip
    are pure offsets along the flange z; a rotation is refused rather than
    guessing the vendor's ABC order."""
    values = [float(v) for v in values]
    if any(abs(v) > 1e-9 for v in values[3:]):
        raise ValueError(f"tool parameters with a rotation are not supported here: {values}")
    pose = np.eye(4)
    pose[:3, 3] = values[:3]
    return pose


def body_params(overrides=None):
    """The robot body parameters: TJ's robot.json / teleop.json values,
    then ``overrides`` (a dict with any of the same keys) on top."""
    robot = json.loads((TJ / "configs" / "robot.json").read_text())
    teleop = json.loads((TJ / "configs" / "teleop.json").read_text())
    params = {
        "source": "TJ_teleoperation_pico 6ff161f configs/robot.json + teleop.json (copied 2026-12-09)",
        "kine_config": robot["kine_config"],
        "base_spacing_mm": robot["base_spacing_mm"],
        "rotation_base_from_operator": {
            side: teleop["arms"][side]["rotation_base_from_operator"] for side in SIDES
        },
        "obstacles_mm": robot["obstacles_mm"],
        "tool_kine_params": {side: robot["arms"][side]["tool_kine_params"] for side in SIDES},
        "tip_kine_params": {side: robot["arms"][side]["tip_kine_params"] for side in SIDES},
        "start_joints_deg": {side: robot["arms"][side]["start_pose"]["joints_deg"] for side in SIDES},
        "table": {k: v for k, v in teleop["table"].items() if not k.startswith("_")},
        "collision": {
            "enabled": teleop["collision"]["enabled"],
            # What a recorded pose must keep: teleop refuses moves that come
            # closer than path_margin_mm (its 30 mm margin_mm only slows it).
            "margin_mm": teleop["collision"]["path_margin_mm"],
            "unchecked_cross_pairs": teleop["collision"]["unchecked_cross_pairs"],
        },
        # A frame-to-frame joint speed above the teleop safety limit
        # (max_joint_step_deg per control tick) counts as a jump.
        "jump_deg_s": teleop["safety"]["max_joint_step_deg"] * teleop["control_hz"],
        # Recorded teleop poses sit up to ~0.6 mm under a clearance plane
        # (the robot working right at it): that much is not a failure.
        "table_tolerance_mm": 1.0,
        # Seed offsets (Checker.SEED_CHANGES) tried when the previous frame's
        # seed fails or moves more than smooth_step_deg (recorded teleop joints
        # move under 2 deg per frame; the vendor IK can swing joints 1/3 or 5/7
        # near the shoulder / wrist singularity).
        "null_space_seeds_deg": [-2.0, 2.0, -5.0, 5.0, -10.0, 10.0, -20.0, 20.0, -45.0, 45.0],
        "smooth_step_deg": 3.0,
        # A jump with joint 2 or 6 this close to 0 is reported as "singular".
        "singular_deg": 5.0,
        "gripper_range_m": [0.0, 0.092],
        "gripper_tolerance_m": 0.002,
    }
    for key, value in (overrides or {}).items():
        if key not in params:
            raise ValueError(f"unknown robot body parameter {key!r}; known: {sorted(params)}")
        if isinstance(params[key], dict) and isinstance(value, dict):
            params[key] = {**params[key], **value}
        else:
            params[key] = value
    return params


class _Kinematics(MarvinKinematics):
    def ik_reason(self, arm, target_tcp, seed, arm_angle=None):
        """(joints, None) or (None, "reach" | "ik" | "limit" | "j67"): MarvinKinematics.ik
        with the reason of a failure kept. With ``arm_angle`` (deg), the
        vendor's ik_nsp instead: the seed's arm plane turned by that angle
        about the shoulder-wrist line, the end pose kept."""
        solver = self._solver(arm)
        if abs(seed[3]) < 1e-6:
            seed = np.asarray(seed, float).copy()
            seed[3] = 1e-3   # the vendor solver refuses a seed with joint 4 at 0
        with suppress_native_stdout():
            data = self._ik_params_cls()
            data.set_input_ik_target_tcp(solver.mat4x4_to_mat1x16(np.asarray(target_tcp, float).tolist()))
            data.set_input_ik_ref_joint([float(v) for v in seed])
            if arm_angle is None:
                solved = solver.ik(structure_data=data)
            else:
                data.set_input_ik_zsp_type(0)
                data.set_input_zsp_angle(float(arm_angle))
                solved = solver.ik_nsp(data)
        if not solved:
            # The struct is filled in place: tell "out of the workspace" apart.
            return None, "reach" if data.get_output_is_out_range() else "ik"
        joints = np.asarray([float(v) for v in solved.get_output_ret_joint()], float)
        if joints.shape != (7,) or not np.all(np.isfinite(joints)) or abs(joints[1]) < 0.05:
            return None, "ik"   # joint 2 within 0.05 deg of 0: singular (vendor doc)
        # ik_nsp answers poses out of the workspace too (2 m away in the
        # tests), with joints that end somewhere else: keep only solutions
        # whose FK lands on the target.
        reached = self.fk(arm, joints)
        target_tcp = np.asarray(target_tcp, float)
        cos = (np.trace(reached[:3, :3].T @ target_tcp[:3, :3]) - 1) / 2
        if np.linalg.norm(reached[:3, 3] - target_tcp[:3, 3]) > FK_TOLERANCE_MM or cos < FK_TOLERANCE_COS:
            return None, "reach"
        if solved.get_output_is_jnt_exd():
            return None, "limit"
        if not j67_within_limit(self._j67_bd.get(arm), joints):
            return None, "j67"
        return joints, None


class Checker:
    """The robot model for one set of body parameters."""

    def __init__(self, params=None):
        self.params = params or body_params()
        p = self.params
        self.kin = _Kinematics(TJ / "configs" / p["kine_config"], p["tool_kine_params"], SIDES)
        for side in SIDES:
            self.kin.set_tip_kine_params(side, p["tip_kine_params"][side])
        # The IK works on the control TCP (tool_kine_params); poses are fingertips.
        # tcp_from_tip: the fingertip frame in the TCP frame (T_tip = T_tcp @ it).
        self.tcp_from_tip = {
            side: np.linalg.inv(_xyzabc(p["tool_kine_params"][side])) @ _xyzabc(p["tip_kine_params"][side])
            for side in SIDES
        }
        self.tip_from_tcp = {side: np.linalg.inv(m) for side, m in self.tcp_from_tip.items()}
        rotation = {side: np.asarray(p["rotation_base_from_operator"][side], float) for side in SIDES}
        obstacles = [Obstacle(o["name"], tuple(o["min"]), tuple(o["max"])) for o in p["obstacles_mm"]]
        self.model = ArmCollisionModel(
            TJ / "assets" / "collision_model.json", self.kin, rotation, float(p["base_spacing_mm"]),
            obstacles, [tuple(pair) for pair in p["collision"]["unchecked_cross_pairs"]],
        )
        self.base_from_W = {side: np.linalg.inv(self.model.base_pose(side)) for side in SIDES}
        table = p["table"]
        self.table = (
            TablePlane(
                TableConfig(**{k: table[k] for k in TableConfig.__dataclass_fields__ if k in table}),
                {side: rotation[side][:, 2] for side in SIDES},
                tool=ToolTableBodies(self.model),
            )
            if table.get("enabled") and table.get("height_mm") is not None
            else None
        )
        self.start = {side: np.asarray(p["start_joints_deg"][side], float) for side in SIDES}

    def tip_in_W(self, side, joints):
        """Fingertip pose in W (4x4, metres) for joint angles (deg)."""
        pose = self.model.base_pose(side) @ self.kin.fk(side, joints) @ self.tcp_from_tip[side]
        pose[:3, 3] /= 1000.0
        return pose

    def _target(self, side, tip_W):
        target = np.array(tip_W, float)
        target[:3, 3] *= 1000.0
        return self.base_from_W[side] @ target @ self.tip_from_tcp[side]

    # Seed changes per offset d (the fallback when the arm-angle search finds
    # nothing): (joint index, sign) pairs. Joints 1 and 3 turn about one axis
    # near the shoulder singularity (joint 2 near 0), joints 5 and 7 near the
    # wrist singularity (joint 6 near 0).
    SEED_CHANGES = (((0, 1), (2, -1)), ((0, 1), (2, 1)), ((4, 1), (6, -1)), ((4, 1), (6, 1)), ((0, 1),), ((2, 1),))
    COARSE_ANGLES = (0.5, -0.5, 1.0, -1.0, 2.0, -2.0, 4.0, -4.0, 8.0, -8.0, 16.0, -16.0)

    def _seeds(self, side, previous):
        """Fallback seeds around the previous solution (or the start pose),
        then around the start pose (SEED_CHANGES by each offset)."""
        anchor = self.start[side] if previous is None else previous
        for base in ([anchor] if previous is None else [anchor, self.start[side]]):
            for delta in self.params["null_space_seeds_deg"]:
                for change in self.SEED_CHANGES:
                    seed = np.array(base, float)
                    for joint, sign in change:
                        seed[joint] += sign * delta
                    yield seed

    def _table_failures(self, side, joints):
        if self.table is None:
            return np.nan, []
        clear = min(self.table.clearances(self.kin, side, joints).values())
        return clear, (["table"] if clear < -self.params["table_tolerance_mm"] else [])

    def _closest_arm_angle(self, side, target, anchor):
        """The vendor ik_nsp solution closest to ``anchor`` over the arm angle
        (coarse scan, then halving steps around the best), or None."""
        def distance(angle):
            joints, _ = self.kin.ik_reason(side, target, anchor, arm_angle=angle)
            return (np.inf, None) if joints is None else (np.max(np.abs(joints - anchor)), joints)

        tried = {0.0: distance(0.0)}
        for angle in self.COARSE_ANGLES:
            tried[angle] = distance(angle)
        best = min(tried, key=lambda a: tried[a][0])
        if not np.isfinite(tried[best][0]):
            return None
        step = 0.25 if abs(best) <= 0.5 else abs(best) / 4
        for _ in range(4):
            for angle in (best - step, best + step):
                if angle not in tried:
                    tried[angle] = distance(angle)
            best = min(tried, key=lambda a: tried[a][0])
            step /= 2
        return tried[best][1]

    def _solve(self, side, tip_W, previous, step_limit, quick=False):
        """(joints, failures, table clearance) for one hand at one frame.

        Vendor IK only (no numerical IK). The arm is redundant and the plain
        vendor ``ik`` does not keep the seed's arm angle: seeded with the
        previous frame's joints it lands a few degrees off, which adds up
        over frames into a joint limit, a jump, or an elbow in the table,
        and near the shoulder singularity (joint 2 near 0) a few degrees of
        arm angle swing joints 1 and 3 by tens of degrees. So unless the plain
        solution is a small step, the arm angle is searched with the vendor's
        ``ik_nsp`` for the solution closest to the previous one; if that one
        still fails (table, jump), a wide arm-angle scan and other seeds give
        more candidates, and the one with the fewest failures, then the
        smallest step, wins."""
        target = self._target(side, tip_W)
        anchor = self.start[side] if previous is None else previous
        smooth = self.params["smooth_step_deg"]

        def judge(joints):
            failures = []
            step = np.max(np.abs(joints - anchor))
            if previous is not None and step > step_limit:
                # At a singularity (joint 2 or 6 near 0) the vendor IK cannot
                # give a continuous solution; teleop's DLS rides through it.
                near = min(abs(joints[1]), abs(joints[5]), abs(previous[1]), abs(previous[5]))
                failures.append("singular" if near < self.params["singular_deg"] else "jump")
            clear, table = self._table_failures(side, joints)
            return (len(failures + table), step), failures + table, clear

        best, first = None, None
        joints, first = self.kin.ik_reason(side, target, anchor)
        if joints is not None:
            key, failures, clear = judge(joints)
            if not failures and (previous is None or key[1] <= smooth):
                return joints, [], clear
            best = (key, joints, failures, clear)
        if previous is not None:
            joints = self._closest_arm_angle(side, target, anchor)
            if joints is not None:
                key, failures, clear = judge(joints)
                if best is None or key < best[0]:
                    best = (key, joints, failures, clear)
                if not failures:
                    return best[1], best[2], best[3]
        if quick:
            return (None, [first], np.nan) if best is None else (best[1], best[2], best[3])
        # The vendor IK's "out of range" depends on the seed too: from an arm
        # that has drifted along the frames it reports it for poses that other
        # seeds reach (51 right-hand frames of stack_cup_3 shifted to
        # (0.025, 0.25, -0.038) m, solved when checked every 5th frame). So
        # "reach" only when the wide scan from the start pose finds nothing either.
        bases = [anchor] if previous is None else [anchor, self.start[side]]
        candidates = [
            joints for joints in
            [self.kin.ik_reason(side, target, base, arm_angle=a)[0] for base in bases for a in np.arange(-90.0, 91.0, 5.0)]
            + [self.kin.ik_reason(side, target, seed)[0] for seed in self._seeds(side, previous)]
            if joints is not None
        ]
        # Smallest step first; the (costly) table check only until one passes.
        for joints in sorted(candidates, key=lambda q: np.max(np.abs(q - anchor))):
            key, failures, clear = judge(joints)
            if best is None or key < best[0]:
                best = (key, joints, failures, clear)
            if "table" not in failures:
                break
        if best is None:
            return None, [first], np.nan
        return best[1], best[2], best[3]

    def check(self, tips, widths, valid, fps, quick=False):
        """Per-frame result for both hands. ``tips``: side -> N x 4 x 4 fingertip
        poses in W (metres, TJ tool axes), ``widths``: side -> N gripper widths
        (m), ``valid``: side -> N bool; ``quick`` skips the wide fallback
        scan (for searches). Returns a dict of arrays."""
        p = self.params
        n = len(next(iter(tips.values())))
        joints = {side: np.full((n, 7), np.nan) for side in SIDES}
        reasons = {side: [[] for _ in range(n)] for side in SIDES}
        table_clear = {side: np.full(n, np.nan) for side in SIDES}
        contact_mm = np.full(n, np.nan)
        contact_pair = [None] * n
        low, high = p["gripper_range_m"]
        tol = p["gripper_tolerance_m"]
        step_limit = p["jump_deg_s"] / fps
        last = {side: None for side in SIDES}   # (frame, joints) of the last solution
        for i in range(n):
            for side in SIDES:
                why = reasons[side][i]
                if not valid[side][i]:
                    why.append("pose_invalid")
                    continue
                width = widths[side][i]
                if np.isfinite(width) and not (low - tol <= width <= high + tol):
                    why.append("gripper")
                # Continuity only counts against the frame right before.
                previous = None if last[side] is None else last[side][1]
                limit = step_limit if last[side] is not None and last[side][0] == i - 1 else np.inf
                solved, failures, clear = self._solve(side, tips[side][i], previous, limit, quick)
                why.extend(failures)
                if solved is None:
                    continue
                joints[side][i] = solved
                table_clear[side][i] = clear
                last[side] = (i, solved)
            if p["collision"]["enabled"] and all(np.isfinite(joints[s][i]).all() for s in SIDES):
                margin = float(p["collision"]["margin_mm"])
                contact = self.model.closest({s: joints[s][i] for s in SIDES}, cutoff_mm=margin)
                if contact is not None:
                    contact_mm[i] = contact.distance_mm
                    contact_pair[i] = contact.label
                    for side, kind in _contact_sides(contact):
                        reasons[side][i].append(kind)
        return {
            "joints": joints, "reasons": reasons, "table_clearance_mm": table_clear,
            "contact_mm": contact_mm, "contact_pair": contact_pair,
        }


def _contact_sides(contact):
    """[(side, reason)] a contact counts against."""
    a, b = contact.a.split(":")[0], contact.b.split(":")[0]
    if b == "obstacle":
        return [(a, "torso" if "torso" in contact.b else "obstacle")]
    if a == b:
        return [(a, "self")]
    return [(a, "arm"), (b, "arm")]


# -- sessions -----------------------------------------------------------------
def _matrices(rot6d):
    rows = np.asarray(rot6d, float).reshape(-1, 2, 3)
    return np.concatenate([rows, np.cross(rows[:, 0], rows[:, 1])[:, None]], 1)


def session_targets(path):
    """A session's frames in W with the TJ tool axes: {"tips", "widths",
    "valid", "fps", "grid", "labels", "frame", "measured"} ("measured": the
    teleop robot's own joints, for the self check)."""
    from . import dataset, frame_info

    extras = {}
    meta, grid, state, _video, _good, report, _reasons = dataset.align(path, extras)
    teleop_mode = dataset.is_teleop(meta)
    _sentence, described, session, offset = dataset.export_frame(path, meta, report, "head", teleop_mode)
    if session.get("W_from_frame") is None:
        raise ValueError(f"{path.name}: 这条录制换算不到机器人基座坐标系 W（{session.get('note', '没有头部 IMU 位置')}）")
    W_from_frame = np.asarray(session["W_from_frame"], float)
    offset = np.zeros(3) if offset is None else np.asarray(offset, float)
    invalid = dataset._invalid_masks(report, len(grid))
    none = np.zeros(len(grid), bool)
    umi_to_tip = frame_info.intrinsic_xyz(frame_info.UMI_ROTATE_TO_MODEL_DEG).T
    tool_R = frame_info.tool_rotations(meta, teleop_mode)
    tips, widths, valid = {}, {}, {}
    for side, col in (("left", 0), ("right", 10)):
        pose = np.tile(np.eye(4), (len(grid), 1, 1))
        pose[:, :3, :3] = W_from_frame[:3, :3] @ _matrices(state[:, col + 3 : col + 9]) @ (
            np.asarray(tool_R[side], float).T @ umi_to_tip
        )
        pose[:, :3, 3] = (state[:, col : col + 3] + offset) @ W_from_frame[:3, :3].T + W_from_frame[:3, 3]
        tips[side] = pose
        widths[side] = np.where(invalid.get(side + ".gripper", none), np.nan, state[:, col + 9])
        valid[side] = ~(invalid.get(side + ".position", none) | invalid.get(side + ".rotation", none))
    labels = _frame_labels(path, grid)
    measured = None
    if teleop_mode and "joints" in extras:
        measured = {"left": extras["joints"][:, :7], "right": extras["joints"][:, 7:], "ok": extras["joints_ok"]}
    return {
        "tips": tips, "widths": widths, "valid": valid, "fps": report["fps"], "grid": grid,
        "labels": labels, "frame": described["name"], "teleop": teleop_mode, "measured": measured,
        "duration_s": meta["duration_s"],
    }


def _frame_labels(path, grid):
    """Each frame's segment label (None outside the segments)."""
    from . import dataset

    labels = [None] * len(grid)
    file = path / "segments.json"
    if not file.is_file():
        return labels
    for segment in json.loads(file.read_text()):
        text = dataset.segment_label(segment)
        if isinstance(text, dict):   # action-table label: task / subtask ids
            text = "/".join(str(text[k]) for k in ("task_id", "subtask_id") if text.get(k)) or text.get("subtask") or text.get("task")
        text = text if isinstance(text, str) else json.dumps(text, ensure_ascii=False)
        start, end = float(segment.get("start_s", 0)), float(segment.get("end_s", 0))
        for i in np.nonzero((grid >= start) & (grid < end))[0]:
            labels[i] = text
    return labels


def translated(tips, translation_m):
    """Both hands' trajectories moved by the same translation in W."""
    shift = np.asarray(translation_m, float)
    out = {}
    for side, pose in tips.items():
        pose = pose.copy()
        pose[:, :3, 3] += shift
        out[side] = pose
    return out


def summarize(result, targets):
    """Ratios over the frames where either hand has a valid pose."""
    n = len(targets["grid"])
    ok = {side: np.array([not r for r in result["reasons"][side]]) for side in SIDES}
    counted = targets["valid"]["left"] | targets["valid"]["right"]
    both = ok["left"] & ok["right"]
    reasons = {}
    for side in SIDES:
        for i, why in enumerate(result["reasons"][side]):
            for reason in dict.fromkeys(why):
                if reason != "pose_invalid" or counted[i]:
                    reasons[f"{side}.{reason}"] = reasons.get(f"{side}.{reason}", 0) + 1
    by_label = {}
    for label in dict.fromkeys(l for l in targets["labels"] if l is not None):
        mask = np.array([l == label for l in targets["labels"]]) & counted
        if mask.any():
            by_label[label] = {"frames": int(mask.sum()), "reachable": round(float(both[mask].mean()), 4)}
    total = int(counted.sum())
    return {
        "frames": n,
        "frames_with_pose": total,
        "reachable_both": round(float(both[counted].mean()), 4) if total else None,
        "reachable": {side: round(float(ok[side][targets["valid"][side]].mean()), 4)
                      if targets["valid"][side].any() else None for side in SIDES},
        "reasons": dict(sorted(reasons.items(), key=lambda kv: -kv[1])),
        "by_label": by_label,
        "min_contact_mm": None if np.isnan(result["contact_mm"]).all() else round(float(np.nanmin(result["contact_mm"])), 1),
    }


def self_check(checker, targets):
    """Teleop only: the recorded fingertips against the measured joints (FK
    agreement) and how far the IK solutions are from them."""
    measured = targets["measured"]
    if measured is None:
        return None
    rows = np.nonzero(measured["ok"] & targets["valid"]["left"] & targets["valid"]["right"])[0]
    rows = rows[:: max(1, len(rows) // 200)]
    position, angle, table = [], [], []
    for side in SIDES:
        for i in rows:
            if checker.table is not None:
                table.append(min(checker.table.clearances(checker.kin, side, measured[side][i]).values()))
            fk = checker.tip_in_W(side, measured[side][i])
            target = targets["tips"][side][i]
            position.append(np.linalg.norm(fk[:3, 3] - target[:3, 3]) * 1000)
            cos = (np.trace(fk[:3, :3].T @ target[:3, :3]) - 1) / 2
            angle.append(np.degrees(np.arccos(np.clip(cos, -1, 1))))
    return {
        "frames": int(len(rows)),
        "fk_position_error_mm": {"median": round(float(np.median(position)), 2), "max": round(float(np.max(position)), 2)},
        "fk_rotation_error_deg": {"median": round(float(np.median(angle)), 3), "max": round(float(np.max(angle)), 3)},
        "measured_min_table_clearance_mm": round(float(np.min(table)), 1) if table else None,
    }


def table_alignment(checker, targets, percentile=TABLE_PERCENTILE):
    """The dz that puts the recording's table on the robot's table plane.

    The table height is the fingertips' low ``percentile`` (both hands, the
    frames with a pose), in W before any translation: the hands keep coming
    back down to the table, so the fingertip heights have a sharp floor there
    (hand-held stack_cup_3 / 4 / 9: -341 to -349 mm at 2 %, each 3-6 mm
    above its 5 % value; a lower percentile picks up pose outliers, -373 mm
    at 1 % on stack_cup_4). It is moved onto the lowest the robot's own
    fingertips go: the table height plus the larger of the fingertip and
    gripper clearances (the gripper body must stay 30 mm above the table, and
    teleop recordings' fingertips bottom out 20-30 mm above it; aligned to
    the bare plane, teleop sessions' own fingertips fail ``table`` on 18 %
    and 91 % of frames). None without a table in the body parameters."""
    table = checker.params["table"]
    if not table.get("enabled") or table.get("height_mm") is None:
        return None
    z = np.concatenate([targets["tips"][side][targets["valid"][side], 2, 3] for side in SIDES])
    if not len(z):
        return None
    floor = float(np.percentile(z, percentile))
    clearance = max(float(table.get("tip_clearance_mm", 0.0)), float(table.get("gripper_clearance_mm", 0.0)))
    plane = (float(table["height_mm"]) + clearance) / 1000
    return {"percentile": percentile, "recording_table_z_m": round(floor, 4), "robot_table_z_m": round(plane, 4),
            "dz_m": round(plane - floor, 4)}


def run_session(path, params=None, translation_m=(0.0, 0.0, 0.0), search=None, checker=None, targets=None,
                z="given"):
    """The check of one session: {"summary", "params", "translation_m", ...}.
    ``search`` = (half range m, smallest step m): also search the translation
    that makes the most frames reachable (:func:`search_translation`).
    ``z``: "given" keeps translation_m's dz, "table" replaces it with
    :func:`table_alignment`'s (a search then moves only x and y), "search"
    lets the search move z too."""
    if z not in Z_MODES:
        raise ValueError(f"z must be one of {Z_MODES}")
    path = Path(path)
    checker = checker or Checker(params)
    targets = targets or session_targets(path)
    translation_m = [float(v) for v in translation_m]
    alignment = table_alignment(checker, targets) if z == "table" else None
    if z == "table":
        if alignment is None:
            raise ValueError(f"{path.name}: 机器人本体参数里没有桌面（table.enabled / height_mm），无法按桌面高度对齐 z")
        translation_m[2] = alignment["dz_m"]
    started = time.monotonic()
    result = checker.check(translated(targets["tips"], translation_m), targets["widths"], targets["valid"], targets["fps"])
    out = {
        "version": VERSION,
        "session": path.name,
        "frame": targets["frame"],
        "teleop": targets["teleop"],
        "translation_m": translation_m,
        "z": z,
        "params": checker.params,
        "summary": summarize(result, targets),
        "seconds": round(time.monotonic() - started, 1),
    }
    if alignment is not None:
        out["table_alignment"] = alignment
    check = self_check(checker, targets)
    if check is not None:
        out["self_check"] = check
    if search:
        out["search"] = search_translation(checker, targets, *search, z=None if z == "search" else translation_m[2])
        # The search scores every stride-th frame; the full check at its best
        # translation is the number to go by (the IK path differs frame to frame).
        best = out["search"]["best_translation_m"]
        out["search"]["best_summary"] = summarize(
            checker.check(translated(targets["tips"], best), targets["widths"], targets["valid"], targets["fps"]), targets)
    out["_result"] = result
    return out


def search_translation(checker, targets, half_m, step_m, stride=5, quick=False, z=None):
    """The (dx, dy, dz) within +-half_m that makes the most frames reachable
    by both hands (only dx, dy with dz fixed at ``z`` when it is given), by
    pattern search: from the best point of a coarse grid,
    try a step along +-x, +-y (+-z),
    move to the best while it improves, halve the step when nothing does,
    down to ``step_m``. Scored on every ``stride``-th frame with the full
    check: the quick IK (no wide fallback scan) underrates shifts where
    another arm angle clears the table (65 % vs 81 % on stack_cup_3)."""
    sub = {key: {side: value[side][::stride] for side in SIDES} for key, value in
           (("tips", targets["tips"]), ("widths", targets["widths"]), ("valid", targets["valid"]))}
    counted = sub["valid"]["left"] | sub["valid"]["right"]
    scores = {}

    def score(shift):
        key = tuple(np.round(shift, 4))
        if key not in scores:
            result = checker.check(translated(sub["tips"], key), sub["widths"], sub["valid"],
                                   targets["fps"] / stride, quick=quick)
            ok = np.array([not a and not b for a, b in zip(result["reasons"]["left"], result["reasons"]["right"])])
            scores[key] = float(ok[counted].mean()) if counted.any() else 0.0
        return scores[key]

    # Start from the best point of a coarse 3 x 3 (x 3) grid, so a start where
    # nothing is reachable (no slope to follow) still finds its way.
    free = 3 if z is None else 2
    base = np.array([0.0, 0.0, 0.0 if z is None else float(z)])
    coarse = []
    for c in np.ndindex(*(3,) * free):
        point = base.copy()
        point[:free] = (np.array(c, float) - 1) * half_m / 2
        coarse.append(point)
    best = max(coarse, key=lambda c: (score(c), -np.linalg.norm(c[:free])))
    step = max(step_m, half_m / 4)
    while True:
        moves = [best + sign * step * axis for axis in np.eye(3)[:free] for sign in (1, -1)]
        moves = [m for m in moves if np.all(np.abs(m[:free]) <= half_m + 1e-9)]
        top = max(moves, key=score, default=None)
        if top is not None and score(top) > score(best) + 1e-9:
            best = top
        elif step / 2 >= step_m - 1e-9:
            step /= 2
        else:
            break
    ranked = sorted(scores.items(), key=lambda kv: (-kv[1], np.linalg.norm(kv[0][:free])))
    return {
        "half_range_m": half_m, "step_m": step_m, "stride": stride, "quick": quick, "tried": len(scores),
        "axes": "xyz" if z is None else "xy", "fixed_dz_m": None if z is None else float(z),
        "best_translation_m": [float(v) for v in np.round(best, 4)], "best_reachable": round(score(best), 4),
        "unshifted_reachable": round(score(np.zeros(3)), 4),
        "dz_only_reachable": None if z is None else round(score(base), 4),
        "top": [{"translation_m": [float(v) for v in t], "reachable": round(v, 4)} for t, v in ranked[:5]],
    }


def sidecar(out):
    """The per-frame sidecar written next to the session."""
    result = out["_result"]
    data = {k: v for k, v in out.items() if k != "_result"}
    data["per_frame"] = {
        side: {
            "reasons": result["reasons"][side],
            "joints_deg": np.round(result["joints"][side], 3).tolist(),
            "table_clearance_mm": np.round(result["table_clearance_mm"][side], 1).tolist(),
        }
        for side in SIDES
    }
    data["per_frame"]["contact_mm"] = np.round(result["contact_mm"], 1).tolist()
    data["per_frame"]["contact_pair"] = result["contact_pair"]
    return json.loads(json.dumps(data, allow_nan=True).replace("NaN", "null"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("sessions", nargs="+", type=Path)
    parser.add_argument("--translate", nargs=3, type=float, default=(0.0, 0.0, 0.0), metavar=("DX", "DY", "DZ"),
                        help="move both hands' trajectories by this much in W (m)")
    parser.add_argument("--search", nargs=2, type=float, metavar=("HALF_RANGE", "STEP"),
                        help="also search the best translation within +-HALF_RANGE, down to STEP (m)")
    parser.add_argument("--z", choices=Z_MODES,
                        help="dz: 'given' (DZ of --translate), 'table' (recording's table on the robot's), "
                             "'search' (searched with x, y); default 'table' with --search, else 'given'")
    parser.add_argument("--params", type=Path, help="JSON file of robot body parameter overrides")
    parser.add_argument("--write", action="store_true", help=f"write {SIDECAR} into each session folder")
    args = parser.parse_args(argv)
    overrides = json.loads(args.params.read_text()) if args.params else None
    checker = Checker(body_params(overrides))
    failed = 0
    for path in args.sessions:
        try:
            out = run_session(path, translation_m=args.translate, search=args.search, checker=checker,
                              z=args.z or ("table" if args.search else "given"))
        except Exception as exc:   # one bad session should not stop the batch
            failed += 1
            print(json.dumps({"session": path.name, "error": str(exc)}, ensure_ascii=False), flush=True)
            continue
        if args.write:
            (path / SIDECAR).write_text(json.dumps(sidecar(out), ensure_ascii=False))
        brief = {k: v for k, v in out.items() if k not in ("_result", "params")}
        print(json.dumps(brief, ensure_ascii=False), flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
