"""Arm-arm and arm-self collision checks on sphere models of the real meshes.

Every rigid body -- the vendor URDF links ``Base``..``Link7`` of each arm, and the tool on each
flange: the gripper body, the fingers (swept over their whole travel) and the camera bracket --
is covered by spheres fitted to its mesh surface (``scripts/build_collision_model.py`` writes
``assets/collision_model.json``). The two arm bases are placed in a common frame W: O's axes
(x right, y forward, z up), origin halfway between the base origins, which are
``robot.json`` ``base_spacing_mm`` apart along x:

    T_W_base(arm) = [R_bo(arm)^T | (-/+ spacing / 2, 0, 0)]

Distance between two bodies = min over sphere pairs of |c1 - c2| - r1 - r2 (negative =
overlap). Checked pairs: every left body against every right body (minus the fixed bases and
the configured ``unchecked_cross_pairs``, e.g. the two grippers' fingers for handing over),
and each arm's tool against its own links, except pairs listed as always in contact
(neighbours, found by sampling in the build script).

Used like the table plane: a DLS step for both arms is shortened (one common fraction) so the
closest pair stays ``margin_mm`` apart, or no closer than it already was; joint-space moves to
the start/end pose are checked along their whole path before they are commanded.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np

from .urdf import find_marvin_urdf
from .urdf import load_urdf

ARMS = ("left", "right")


def fit_spheres(points: np.ndarray, cell_mm: float, pad_mm: float = 1.0) -> np.ndarray:
    """Cover ``points`` (N x 3, mm) with spheres: one per occupied ``cell_mm`` cube, centred on
    the cube's points, radius = farthest point + ``pad_mm``. Returns S x 4 (x, y, z, r)."""
    keys = np.floor(points / cell_mm).astype(np.int64)
    _, cluster = np.unique(keys, axis=0, return_inverse=True)
    cluster = cluster.reshape(-1)
    count = cluster.max() + 1
    centres = np.zeros((count, 3))
    np.add.at(centres, cluster, points)
    centres /= np.bincount(cluster, minlength=count)[:, None]
    radius = np.zeros(count)
    np.maximum.at(radius, cluster, np.linalg.norm(points - centres[cluster], axis=1))
    return np.column_stack([centres, radius + pad_mm])


def surface_points(vertices: np.ndarray, faces: np.ndarray, spacing_mm: float) -> np.ndarray:
    """Points on a triangle mesh no farther than ~``spacing_mm`` apart (vertices, plus
    barycentric samples on triangles larger than the spacing)."""
    out = [vertices]
    a, b, c = vertices[faces[:, 0]], vertices[faces[:, 1]], vertices[faces[:, 2]]
    longest = np.max([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1), np.linalg.norm(a - c, axis=1)], axis=0)
    for n in np.unique(np.ceil(longest / spacing_mm).astype(int)):
        if n < 2:
            continue
        sel = np.ceil(longest / spacing_mm).astype(int) == n
        u, v = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = (u + v) <= n
        u, v = u[keep] / n, v[keep] / n
        pa, pb, pc = a[sel][:, None], b[sel][:, None], c[sel][:, None]
        out.append((pa + u[None, :, None] * (pb - pa) + v[None, :, None] * (pc - pa)).reshape(-1, 3))
    return np.concatenate(out)


@dataclass(frozen=True)
class Body:
    name: str  # "Link4_L", "gripper", ...
    frame: str  # the URDF link it is attached to, or "flange"
    spheres: np.ndarray  # S x 4 in that frame (mm)
    centre: np.ndarray  # bounding sphere of all spheres, for a cheap pre-check
    bound: float


@dataclass(frozen=True)
class Contact:
    distance_mm: float
    a: str  # "left:Link4_L"
    b: str  # "right:gripper"

    @property
    def label(self) -> str:
        return f"{self.a}~{self.b}"


class ArmCollisionModel:
    """Sphere bodies of both arms in the common frame W."""

    def __init__(
        self,
        model_path: str | Path,
        kinematics,
        rotation_base_from_operator: Mapping[str, np.ndarray],
        base_spacing_mm: float,
        obstacles: Sequence = (),
        unchecked_cross_pairs: Sequence[tuple[str, str]] = (),
    ):
        model_path = Path(model_path)
        data = json.loads(model_path.read_text())
        root = model_path.parent
        self.cell_mm = float(data["cell_mm"])
        self._urdf = {arm: load_urdf(find_marvin_urdf(root / data["arm_urdf_dir"], arm)) for arm in ARMS}
        self._link7_to_flange = {arm: np.asarray(data["link7_to_flange"][arm]) for arm in ARMS}
        self._bodies: dict[str, list[Body]] = {}
        for arm in ARMS:
            bodies = []
            for entry in data["bodies"][arm]:
                spheres = np.asarray(entry["spheres"], dtype=np.float64)
                lo, hi = spheres[:, :3].min(axis=0), spheres[:, :3].max(axis=0)
                centre = 0.5 * (lo + hi)
                bound = float(np.max(np.linalg.norm(spheres[:, :3] - centre, axis=1) + spheres[:, 3]))
                bodies.append(Body(entry["name"], entry["frame"], spheres, centre, bound))
            self._bodies[arm] = bodies
        self._skip_self = {arm: {tuple(sorted(p)) for p in data["self_pairs_skipped"][arm]} for arm in ARMS}
        self._skip_cross = {tuple(p) for p in data["cross_pairs_skipped"]}
        for left, right in unchecked_cross_pairs:  # (left body, right body), e.g. the two fingers
            for arm, name in (("left", left), ("right", right)):
                if name not in {b.name for b in self._bodies[arm]}:
                    raise ValueError(f"unchecked cross pair ({left}, {right}): {arm} arm has no body {name!r}")
            self._skip_cross.add((left, right))
        self.unchecked_cross_pairs = tuple(tuple(p) for p in unchecked_cross_pairs)
        self._base = {}
        for arm, sign in (("left", -1.0), ("right", 1.0)):
            base = np.eye(4)
            base[:3, :3] = np.asarray(rotation_base_from_operator[arm]).T
            base[0, 3] = sign * base_spacing_mm / 2.0
            self._base[arm] = base
        self._kin = kinematics
        self.base_spacing_mm = base_spacing_mm
        # Fixed boxes in W (e.g. the torso): (name, centre, half size). Checked against every
        # body except the bases, which are mounted on them.
        self.obstacles = tuple(
            (o.name, (np.asarray(o.min_mm) + np.asarray(o.max_mm)) / 2.0, (np.asarray(o.max_mm) - np.asarray(o.min_mm)) / 2.0)
            for o in obstacles
        )
        self._fixed = {arm: self._bodies[arm][0].name for arm in ARMS}  # Base_L / Base_R
        self.source = model_path

    def base_pose(self, arm: str) -> np.ndarray:
        """T_W_base for ``arm`` (4x4, mm)."""
        return self._base[arm].copy()

    def body_names(self, arm: str) -> tuple[str, ...]:
        return tuple(b.name for b in self._bodies[arm])

    def frames(self, arm: str, joints_deg: Sequence[float]) -> dict[str, np.ndarray]:
        """Pose in W of every frame a body hangs on (URDF links and the flange)."""
        poses = self._urdf[arm].arm_link_poses(joints_deg)
        poses["flange"] = poses[self._urdf[arm].links[-1]] @ self._link7_to_flange[arm]
        return {name: self._base[arm] @ pose for name, pose in poses.items()}

    def spheres(self, arm: str, joints_deg: Sequence[float]) -> dict[str, tuple[np.ndarray, float, np.ndarray]]:
        """Per body: (spheres S x 4 in W, bound radius, bound centre in W)."""
        frames = self.frames(arm, joints_deg)
        out = {}
        for body in self._bodies[arm]:
            pose = frames[body.frame]
            world = body.spheres.copy()
            world[:, :3] = body.spheres[:, :3] @ pose[:3, :3].T + pose[:3, 3]
            out[body.name] = (world, body.bound, pose[:3, :3] @ body.centre + pose[:3, 3])
        return out

    def _pairs(self) -> tuple[np.ndarray, np.ndarray]:
        """Checked pairs as two index arrays into the flat body list (left bodies, then right)."""
        if not hasattr(self, "_pair_index"):
            flat = [(arm, name) for arm in ARMS for name in self.body_names(arm)]
            ia, ib = [], []
            for i, (arm_a, a) in enumerate(flat):
                for j, (arm_b, b) in enumerate(flat[i + 1 :], start=i + 1):
                    if arm_a == arm_b:
                        skip = tuple(sorted((a, b))) in self._skip_self[arm_a]
                    else:
                        skip = (a, b) in self._skip_cross
                    if not skip:
                        ia.append(i)
                        ib.append(j)
            self._flat = flat
            self._pair_index = (np.array(ia), np.array(ib))
        return self._pair_index

    def closest(self, joints: Mapping[str, Sequence[float]], *, cutoff_mm: float = np.inf) -> Contact | None:
        """The closest checked pair for both arms' joints (deg), or None if every pair is at
        least ``cutoff_mm`` apart (bounding-sphere pre-check: far pairs are not measured)."""
        ia, ib = self._pairs()
        world = [entry for arm in ARMS for entry in self.spheres(arm, joints[arm]).values()]
        centres = np.array([w[2] for w in world])
        bounds = np.array([w[1] for w in world])
        lower = np.linalg.norm(centres[ia] - centres[ib], axis=1) - bounds[ia] - bounds[ib]
        best: Contact | None = None
        limit = cutoff_mm
        if self.obstacles:
            best = self._closest_obstacle(world, limit)
        for k in np.argsort(lower):
            if lower[k] >= min(limit, best.distance_mm if best else np.inf):
                break  # sorted: no later pair can be closer
            sa, sb = world[ia[k]][0], world[ib[k]][0]
            diff = sa[:, None, :3] - sb[None, :, :3]
            d = float((np.sqrt(np.einsum("ijk,ijk->ij", diff, diff)) - sa[:, None, 3] - sb[None, :, 3]).min())
            if d < limit and (best is None or d < best.distance_mm):
                (arm_a, a), (arm_b, b) = self._flat[ia[k]], self._flat[ib[k]]
                best = Contact(d, f"{arm_a}:{a}", f"{arm_b}:{b}")
        return best

    def _closest_obstacle(self, world, limit: float) -> Contact | None:
        """Closest (body, obstacle box) pair under ``limit`` (signed sphere-box distance)."""
        best = None
        for (arm, name), (spheres, bound, centre) in zip(self._flat, world):
            if name == self._fixed[arm]:
                continue
            for box, box_centre, half in self.obstacles:
                if _box_distance(centre[None], box_centre, half)[0] - bound >= min(limit, best.distance_mm if best else np.inf):
                    continue
                d = float((_box_distance(spheres[:, :3], box_centre, half) - spheres[:, 3]).min())
                if d < limit and (best is None or d < best.distance_mm):
                    best = Contact(d, f"{arm}:{name}", f"obstacle:{box}")
        return best

    def lowest(self, arm: str, joints_deg: Sequence[float], up_base: np.ndarray, names: Sequence[str]) -> dict[str, float]:
        """Lowest point (mm, along ``up_base`` in the arm's base frame) of the named bodies."""
        frames = self._urdf[arm].arm_link_poses(joints_deg)
        frames["flange"] = frames[self._urdf[arm].links[-1]] @ self._link7_to_flange[arm]
        out = {}
        for body in self._bodies[arm]:
            if body.name in names:
                pose = frames[body.frame]
                heights = (body.spheres[:, :3] @ pose[:3, :3].T + pose[:3, 3]) @ up_base - body.spheres[:, 3]
                out[body.name] = float(heights.min())
        return out


def _box_distance(points: np.ndarray, centre: np.ndarray, half: np.ndarray) -> np.ndarray:
    """Signed distance (mm) from points (N x 3) to an axis-aligned box; negative inside."""
    q = np.abs(points - centre) - half
    return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(q.max(axis=1), 0.0)


TOOL_BODIES = ("gripper", "fingers", "bracket")


class ToolTableBodies:
    """The tool bodies of an :class:`ArmCollisionModel`, for :class:`~tj_pico_teleop.collision.TablePlane`."""

    def __init__(self, model: ArmCollisionModel, names: Sequence[str] = TOOL_BODIES):
        self._model = model
        self.names = tuple(names)

    def lowest(self, arm: str, joints_deg: Sequence[float], up_base: np.ndarray) -> dict[str, float]:
        return self._model.lowest(arm, joints_deg, up_base, self.names)


class CollisionGuard:
    """Keeps the closest pair at least ``margin_mm`` apart (or no closer than it already is)."""

    def __init__(self, model: ArmCollisionModel, margin_mm: float):
        self.model = model
        self.margin_mm = margin_mm

    def shorten(
        self, start: Mapping[str, np.ndarray], end: Mapping[str, np.ndarray], iterations: int = 8
    ) -> tuple[float, Contact | None]:
        """Largest common fraction t in [0, 1] of the move start -> end (both arms) that keeps
        the closest pair at least min(margin, its distance at start) apart, and the contact that
        limits it (None if t = 1 with no pair inside the margin)."""
        lerp = lambda t: {arm: start[arm] + t * (end[arm] - start[arm]) for arm in ARMS}
        hit = self.model.closest(end, cutoff_mm=self.margin_mm)
        if hit is None:
            return 1.0, None
        now = self.model.closest(start, cutoff_mm=self.margin_mm)
        # Outside the margin: stop at the margin. Already inside: never closer than now (no
        # tolerance that would let the pair creep in a little every tick).
        floor = min(self.margin_mm, now.distance_mm if now is not None else self.margin_mm) - 1e-3
        if hit.distance_mm >= floor:
            return 1.0, hit  # inside the margin but not getting closer than allowed
        low, high = 0.0, 1.0
        for _ in range(iterations):
            mid = 0.5 * (low + high)
            contact = self.model.closest(lerp(mid), cutoff_mm=self.margin_mm)
            if contact is None or contact.distance_mm >= floor:
                low = mid
            else:
                high = mid
        return low, hit

    def path_violation(
        self, start: Mapping[str, np.ndarray], end: Mapping[str, np.ndarray], margin_mm: float, samples: int = 61
    ) -> tuple[Contact, float] | None:
        """First pose along the joint-space line start -> end (both arms together) where a pair
        comes closer than min(margin_mm, its distance at start), as (contact, fraction), or None."""
        now = self.model.closest(start, cutoff_mm=margin_mm)
        floor = min(margin_mm, now.distance_mm if now is not None else margin_mm) - 0.5
        for t in np.linspace(0.0, 1.0, samples):
            pose = {arm: np.asarray(start[arm]) + t * (np.asarray(end[arm]) - np.asarray(start[arm])) for arm in ARMS}
            contact = self.model.closest(pose, cutoff_mm=margin_mm)
            if contact is not None and contact.distance_mm < floor:
                return contact, float(t)
        return None
