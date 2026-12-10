"""Offline MARVIN kinematics (vendor ``libKine``), one solver instance per arm.

Pure math: no network traffic and no controller needed, so the same solver serves the
real controller (:class:`tj_marvin.controller.TJRobotController`) and offline
simulation/dry runs.

Caveat: the vendor libKine keeps its state (kinematic model, tool) per arm index *process-wide*.
Two instances in one process with different tools overwrite each other's tool; create one
instance per process (or use the same tool everywhere). :meth:`MarvinKinematics.link_points`
is plain numpy and does not depend on that state.

Conventions (vendor SDK):
    - 4x4 homogeneous transforms with translation in **mm**, in that arm's base frame.
    - Joint angles in degrees, joint_1..joint_7.
    - The tool offset (XYZ mm, ABC deg relative to the flange) is applied inside the
      solver, so ``fk``/``ik`` work on the gripper TCP, not the flange.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import logging
from pathlib import Path

import numpy as np

from ._native import suppress_native_stdout
from .config import VALID_ARMS
from .joint_limits import j67_within_limit
from .sdk_loader import load_marvin_kine

LOGGER = logging.getLogger(__name__)

# Marvin_Kine.load_config's arm_type convention: left = 0, right = 1.
ARM_INDEX = {"left": 0, "right": 1}


class MarvinKinematics:
    """Forward/inverse kinematics for one or both MARVIN arms."""

    def __init__(
        self,
        kine_config_path: str | Path,
        tool_kine_params: Mapping[str, Sequence[float]],
        arms: Sequence[str] = VALID_ARMS,
        sdk_dir: str | Path | None = None,
    ):
        config_path = Path(kine_config_path).expanduser().resolve()
        if not config_path.is_file():
            raise FileNotFoundError(f"MARVIN kinematics config not found: {config_path}")
        kine_cls, self._ik_params_cls = load_marvin_kine(sdk_dir)
        self._arms = tuple(arms)
        self._solvers: dict[str, object] = {}
        # Each arm's joint-6/7 interference curves (the *.MvKDCfg BD block).
        self._j67_bd: dict[str, object] = {}
        # Each arm's PNVA block: per joint [positive limit, negative limit, max speed, max accel] (deg, deg/s, deg/s^2).
        self._pnva: dict[str, np.ndarray] = {}
        # Each arm's DH table (8 rows: 7 joints + flange; modified DH: alpha_{i-1}, a_{i-1}, d_i, theta offset)
        # and tool transform (flange -> TCP), for :meth:`link_points`.
        self._dh: dict[str, np.ndarray] = {}
        self._tool: dict[str, np.ndarray] = {}
        self._tip: dict[str, np.ndarray] = {}  # flange -> physical fingertip; defaults to the tool (TCP)
        for arm in self._arms:
            if arm not in ARM_INDEX:
                raise ValueError(f"Unknown arm {arm!r}; valid arms are {VALID_ARMS}")
            tool = [float(v) for v in tool_kine_params.get(arm, [0.0] * 6)]
            if len(tool) != 6:
                raise ValueError(f"tool_kine_params[{arm!r}] must have 6 values, got {len(tool)}")
            arm_index = ARM_INDEX[arm]
            with suppress_native_stdout():
                solver = kine_cls()
                solver.log_switch(0)
                ini = solver.load_config(arm_type=arm_index, config_path=str(config_path))
                if not ini:
                    raise RuntimeError(f"Marvin_Kine.load_config failed for arm {arm!r} ({config_path})")
                if not solver.initial_kine(
                    robot_type=ini["TYPE"][arm_index],
                    dh=ini["DH"][arm_index],
                    pnva=ini["PNVA"][arm_index],
                    j67=ini["BD"][arm_index],
                ):
                    raise RuntimeError(f"Marvin_Kine.initial_kine failed for arm {arm!r}")
                solver.set_tool_kine(solver.xyzabc_to_mat4x4(tool))
            self._solvers[arm] = solver
            self._j67_bd[arm] = ini["BD"][arm_index]
            pnva = np.asarray(ini["PNVA"][arm_index], dtype=np.float64)
            if pnva.shape != (7, 4) or not np.all(np.isfinite(pnva)) or np.any(pnva[:, 1] >= pnva[:, 0]):
                raise RuntimeError(f"unexpected PNVA block for arm {arm!r} in {config_path}: {pnva.tolist()}")
            self._pnva[arm] = pnva
            dh = np.asarray(ini["DH"][arm_index], dtype=np.float64)
            if dh.shape != (8, 4) or not np.all(np.isfinite(dh)):
                raise RuntimeError(f"unexpected DH block for arm {arm!r} in {config_path}: {dh.tolist()}")
            self._dh[arm] = dh
            with suppress_native_stdout():
                self._tool[arm] = np.asarray(solver.xyzabc_to_mat4x4(tool), dtype=np.float64)
            self._tip[arm] = self._tool[arm].copy()

    @property
    def arms(self) -> tuple[str, ...]:
        return self._arms

    def fk(self, arm: str, joints_deg: Sequence[float]) -> np.ndarray:
        """TCP pose (4x4, translation in mm) for ``joints_deg``."""
        solver = self._solver(arm)
        joints = _seven_finite(joints_deg, "joints_deg")
        with suppress_native_stdout():
            mat = solver.fk(joints)
        if not mat:
            raise RuntimeError(f"fk() failed for arm {arm!r}, joints={joints}")
        return np.asarray(mat, dtype=np.float64)

    def jacobian(self, arm: str, joints_deg: Sequence[float]) -> np.ndarray:
        """Geometric Jacobian (6x7) of the TCP at ``joints_deg``, in the arm's base frame.

        Rows 0-2: TCP linear velocity in **m/rad**; rows 3-5: angular velocity in rad/rad.
        (Checked against finite differences of :meth:`fk`.)
        """
        solver = self._solver(arm)
        joints = _seven_finite(joints_deg, "joints_deg")
        with suppress_native_stdout():
            jac = solver.joints2JacobMatrix(joints)
        if not jac:
            raise RuntimeError(f"joints2JacobMatrix() failed for arm {arm!r}, joints={joints}")
        result = np.asarray(jac, dtype=np.float64)
        if result.shape != (6, 7) or not np.all(np.isfinite(result)):
            raise RuntimeError(f"joints2JacobMatrix() returned an invalid matrix for arm {arm!r}")
        return result

    def joint_limits(self, arm: str) -> tuple[np.ndarray, np.ndarray]:
        """(lower, upper) joint position limits in degrees, from the config's PNVA block."""
        pnva = self._pnva_of(arm)
        return pnva[:, 1].copy(), pnva[:, 0].copy()

    def joint_speed_limits(self, arm: str) -> tuple[np.ndarray, np.ndarray]:
        """(max speed deg/s, max acceleration deg/s^2) per joint, from the config's PNVA block."""
        pnva = self._pnva_of(arm)
        return pnva[:, 2].copy(), pnva[:, 3].copy()

    def set_tip_kine_params(self, arm: str, tip_xyzabc: Sequence[float]) -> None:
        """Physical fingertip relative to the flange (XYZ mm, ABC deg), when the TCP used for
        control (``tool_kine_params``) is not the fingertip. Only affects :meth:`link_points`."""
        solver = self._solver(arm)
        tip = [float(v) for v in tip_xyzabc]
        if len(tip) != 6 or not all(np.isfinite(tip)):
            raise ValueError(f"tip_xyzabc must be 6 finite values, got {tip}")
        with suppress_native_stdout():
            self._tip[arm] = np.asarray(solver.xyzabc_to_mat4x4(tip), dtype=np.float64)

    def link_points(self, arm: str, joints_deg: Sequence[float]) -> dict[str, np.ndarray]:
        """Positions (mm, arm base frame) of points along the arm, for collision checks.

        Computed in numpy from the config's DH table (modified DH, checked to match the vendor
        :meth:`fk` exactly): ``elbow`` (joint 4 axis), ``wrist`` (joint 6/7 axes), ``flange``,
        ``tcp`` (the control point, ``tool_kine_params``), ``tip`` (the physical fingertip, see
        :meth:`set_tip_kine_params`; the TCP if not set) and ``tool_mid`` (halfway flange -> tip).
        """
        points = self.link_points_batch(arm, np.asarray([_seven_finite(joints_deg, "joints_deg")]))
        return {name: value[0] for name, value in points.items()}

    def link_points_batch(self, arm: str, joints_deg: np.ndarray) -> dict[str, np.ndarray]:
        """:meth:`link_points` for N configurations at once (``joints_deg``: N x 7): name -> N x 3."""
        frames, tcp, tip = self.chain_batch(arm, joints_deg)
        flange = frames[:, 7, :3, 3]
        return {
            "elbow": frames[:, 3, :3, 3].copy(),
            "wrist": frames[:, 5, :3, 3].copy(),
            "flange": flange.copy(),
            "tool_mid": 0.5 * (flange + tip[:, :3, 3]),
            "tcp": tcp[:, :3, 3].copy(),
            "tip": tip[:, :3, 3].copy(),
        }

    def chain_batch(self, arm: str, joints_deg: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Numpy forward kinematics for N configurations (``joints_deg``: N x 7, degrees).

        Returns ``(frames, tcp, tip)``: the 8 DH frames (N x 8 x 4 x 4; frame i is joint i+1's
        axis frame, frame 7 the flange), the TCP pose (N x 4 x 4, = :meth:`fk`) and the fingertip
        pose (N x 4 x 4), all in mm in the arm's base frame. No vendor call, no process-wide state.
        """
        self._solver(arm)
        q = np.radians(np.asarray(joints_deg, dtype=np.float64))
        if q.ndim != 2 or q.shape[1] != 7 or not np.all(np.isfinite(q)):
            raise ValueError(f"joints_deg must be a finite N x 7 array, got shape {q.shape}")
        dh = self._dh[arm]
        n = q.shape[0]
        frames = np.empty((n, 8, 4, 4))
        pose = np.broadcast_to(np.eye(4), (n, 4, 4))
        for i in range(8):
            alpha, a, d, offset = dh[i]
            theta = np.radians(offset) + (q[:, i] if i < 7 else 0.0)
            pose = pose @ _modified_dh_batch(np.radians(alpha), a, d, np.broadcast_to(theta, (n,)))
            frames[:, i] = pose
        return frames, pose @ self._tool[arm], pose @ self._tip[arm]

    def tip_fk_copy(self) -> DhTipFk:
        """An independent numpy fingertip FK (copies of the DH tables and tip transforms) for
        another thread. Never build a second :class:`MarvinKinematics` for that: the vendor
        library keeps the tool per arm process-wide, so a new instance with another tool moves
        this instance's TCP too."""
        return DhTipFk({arm: self._dh[arm].copy() for arm in self._arms}, {arm: self._tip[arm].copy() for arm in self._arms})

    def configuration_ok(self, arm: str, joints_deg: Sequence[float]) -> bool:
        """Joint-6/7 interference check only (position limits are checked separately)."""
        self._solver(arm)
        return bool(j67_within_limit(self._j67_bd.get(arm), np.asarray(joints_deg, dtype=np.float64)))

    def ik(self, arm: str, target_tcp: np.ndarray, seed_joints_deg: Sequence[float]) -> np.ndarray | None:
        """Joint angles (deg) reaching ``target_tcp`` (4x4, mm), closest to ``seed_joints_deg``.

        Returns ``None`` when the target is unreachable, past a joint limit, or inside
        the joint-6/7 interference zone. Only the solution closest to the seed is ever
        considered: switching to another IK branch would make the arm jump.
        """
        solver = self._solver(arm)
        seed = _seven_finite(seed_joints_deg, "seed_joints_deg")
        if abs(seed[3]) < 1e-6:
            # Vendor requirement: "参考角第四关节不能为零" (the seed's 4th joint must be non-zero).
            LOGGER.debug("IK seed for arm %r has joint_4 == 0; vendor solver rejects it", arm)
            return None
        target = np.asarray(target_tcp, dtype=np.float64)
        if target.shape != (4, 4) or not np.all(np.isfinite(target)):
            raise ValueError(f"target_tcp must be a finite 4x4 matrix, got shape {target.shape}")
        with suppress_native_stdout():
            params = self._ik_params_cls()
            params.set_input_ik_target_tcp(solver.mat4x4_to_mat1x16(target.tolist()))
            params.set_input_ik_ref_joint(seed)
            solved = solver.ik(structure_data=params)
        if not solved:
            return None
        if solved.get_output_is_jnt_exd():
            LOGGER.debug("IK solution for arm %r exceeds a joint limit; discarded", arm)
            return None
        joints = np.asarray([float(v) for v in solved.get_output_ret_joint()], dtype=np.float64)
        if joints.shape != (7,) or not np.all(np.isfinite(joints)):
            return None
        if not j67_within_limit(self._j67_bd.get(arm), joints):
            LOGGER.debug(
                "IK solution for arm %r puts joints 6/7 at (%.2f, %.2f) deg inside their interference zone; "
                "discarded",
                arm,
                joints[5],
                joints[6],
            )
            return None
        return joints

    def _pnva_of(self, arm: str) -> np.ndarray:
        self._solver(arm)
        return self._pnva[arm]

    def _solver(self, arm: str):
        try:
            return self._solvers[arm]
        except KeyError:
            raise ValueError(f"Arm {arm!r} has no kinematics loaded (arms={self._arms})") from None


def _modified_dh_batch(alpha: float, a: float, d: float, theta: np.ndarray) -> np.ndarray:
    """Modified-DH link transform (alpha_{i-1}, a_{i-1}, d_i, theta_i) for N joint angles ``theta``: N x 4 x 4."""
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    out = np.zeros(theta.shape + (4, 4))
    out[:, 0, 0], out[:, 0, 1], out[:, 0, 3] = ct, -st, a
    out[:, 1, 0], out[:, 1, 1], out[:, 1, 2], out[:, 1, 3] = st * ca, ct * ca, -sa, -sa * d
    out[:, 2, 0], out[:, 2, 1], out[:, 2, 2], out[:, 2, 3] = st * sa, ct * sa, ca, ca * d
    out[:, 3, 3] = 1.0
    return out


def _seven_finite(values: Sequence[float], label: str) -> list[float]:
    result = [float(v) for v in values]
    if len(result) != 7:
        raise ValueError(f"{label} must have 7 values, got {len(result)}")
    if not all(np.isfinite(result)):
        raise ValueError(f"{label} must be finite, got {result}")
    return result


class DhTipFk:
    """Fingertip pose (4x4, mm, arm base frame) from private copies of the DH tables: no vendor
    call and no state shared with anything (see :meth:`MarvinKinematics.tip_fk_copy`)."""

    def __init__(self, dh: Mapping[str, np.ndarray], tip: Mapping[str, np.ndarray]):
        self._dh = {arm: np.array(table, dtype=np.float64) for arm, table in dh.items()}
        self._tip = {arm: np.array(pose, dtype=np.float64) for arm, pose in tip.items()}

    def fk(self, arm: str, joints_deg: Sequence[float]) -> np.ndarray:
        q = np.radians(np.asarray(_seven_finite(joints_deg, "joints_deg"), dtype=np.float64))
        pose = np.eye(4)
        for i, (alpha, a, d, offset) in enumerate(self._dh[arm]):
            theta = np.radians(offset) + (q[i] if i < 7 else 0.0)
            pose = pose @ _modified_dh_batch(np.radians(alpha), a, d, np.array([theta]))[0]
        return pose @ self._tip[arm]
