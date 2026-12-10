"""URDF models of the MARVIN arms and the gripper: link meshes and link poses, in numpy.

* Arms: the vendor ships ``TJ_FX_ROBOT_CONTRL_SDK/URDF/Marvin M6-CCS-696-urdf_V4.0`` with one URDF
  per arm (``Marvin M6-S-L-...`` / ``Marvin M6-S-R-...``), each rooted at that arm's base frame.
  Its joint origins match the vendor DH (:class:`tj_marvin.MarvinKinematics`) to < 0.01 mm, so
  the base frame is the one ``fk`` uses. The DH flange frame (where ``tool_kine_params`` is
  applied) is a fixed transform from ``Link7``: :func:`flange_from_link7`.
* Gripper: ``assets/marvin_gripper_description`` (OmniGripper, straight), rooted at ``flange``,
  with two prismatic fingers (0 = open, 0.05 m = closed).
* Camera bracket: ``assets/marvin_camera_bracket``, rooted at ``flange`` (mount documented there).
* The arm URDF folder is copied to ``assets/Marvin M6-CCS-696-urdf_V4.0``.

Units here: mm (URDF and STL files are in metres). Plain numpy, no ROS / URDF library.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

URDF_SIDE = {"left": "L", "right": "R"}
ASSETS = Path(__file__).resolve().parents[2] / "assets"
ARM_URDF_ROOT = ASSETS / "Marvin M6-CCS-696-urdf_V4.0"
GRIPPER_URDF = ASSETS / "marvin_gripper_description/urdf/straight_gripper.urdf"
CAMERA_BRACKET_URDF = ASSETS / "marvin_camera_bracket/urdf/camera_bracket.urdf"


@dataclass(frozen=True)
class UrdfJoint:
    name: str
    type: str  # revolute / continuous / prismatic / fixed
    parent: str
    child: str
    origin: np.ndarray  # 4x4, mm
    axis: np.ndarray  # unit 3-vector in the child frame
    mimic: tuple[str, float, float] | None = None  # (joint, multiplier, offset)


@dataclass(frozen=True)
class UrdfModel:
    path: Path
    root: str
    links: tuple[str, ...]  # root first, parents before children
    joints: tuple[UrdfJoint, ...]  # parents before children
    meshes: dict[str, Path]  # link -> STL file (visual geometry)
    mesh_scales: dict[str, np.ndarray]  # link -> URDF mesh scale (file units -> m)

    @property
    def actuated(self) -> tuple[str, ...]:
        """Movable joints without a mimic, in file order."""
        return tuple(j.name for j in self.joints if j.type != "fixed" and j.mimic is None)

    def link_poses(self, values: Mapping[str, float] | None = None, root_pose: np.ndarray | None = None) -> dict[str, np.ndarray]:
        """Pose (4x4, mm) of every link. ``values``: joint name -> angle (rad) or offset (m);
        missing joints are at 0. ``root_pose``: the root link's pose (default identity)."""
        values = dict(values or {})
        poses = {self.root: np.eye(4) if root_pose is None else np.asarray(root_pose, dtype=np.float64)}
        for joint in self.joints:
            value = values.get(joint.name, 0.0)
            if joint.mimic is not None:
                source, multiplier, offset = joint.mimic
                value = values.get(source, 0.0) * multiplier + offset
            motion = np.eye(4)
            if joint.type in ("revolute", "continuous"):
                motion = _axis_rotation(joint.axis, value)
            elif joint.type == "prismatic":
                motion[:3, 3] = joint.axis * value * 1000.0
            poses[joint.child] = poses[joint.parent] @ joint.origin @ motion
        return poses

    def arm_link_poses(self, joints_deg) -> dict[str, np.ndarray]:
        """For an arm URDF: link poses for the 7 joint angles in degrees (base frame)."""
        q = np.radians(np.asarray(joints_deg, dtype=np.float64))
        names = self.actuated
        if q.shape != (len(names),):
            raise ValueError(f"expected {len(names)} joint values, got shape {q.shape}")
        return self.link_poses(dict(zip(names, q)))


def load_urdf(path: str | Path) -> UrdfModel:
    path = Path(path)
    root_el = ET.parse(path).getroot()
    joints = []
    for element in root_el.findall("joint"):
        origin = element.find("origin")
        transform = np.eye(4)
        if origin is not None:
            transform[:3, :3] = _rpy(*(float(v) for v in origin.get("rpy", "0 0 0").split()))
            transform[:3, 3] = [1000.0 * float(v) for v in origin.get("xyz", "0 0 0").split()]
        axis_el = element.find("axis")
        axis = np.array([float(v) for v in (axis_el.get("xyz") if axis_el is not None else "1 0 0").split()])
        mimic_el = element.find("mimic")
        mimic = None
        if mimic_el is not None:
            mimic = (mimic_el.get("joint"), float(mimic_el.get("multiplier", 1.0)), float(mimic_el.get("offset", 0.0)))
        joints.append(
            UrdfJoint(
                name=element.get("name"),
                type=element.get("type"),
                parent=element.find("parent").get("link"),
                child=element.find("child").get("link"),
                origin=transform,
                axis=axis / np.linalg.norm(axis),
                mimic=mimic,
            )
        )
    children = {j.child for j in joints}
    roots = [el.get("name") for el in root_el.findall("link") if el.get("name") not in children]
    if len(roots) != 1:
        raise ValueError(f"{path}: expected one root link, found {roots}")
    # Order joints parents-first (a tree walk from the root).
    ordered, frontier = [], [roots[0]]
    while frontier:
        link = frontier.pop(0)
        for joint in joints:
            if joint.parent == link:
                ordered.append(joint)
                frontier.append(joint.child)
    if len(ordered) != len(joints):
        raise ValueError(f"{path}: joints do not form one tree")
    meshes, scales = {}, {}
    for element in root_el.findall("link"):
        mesh = element.find("visual/geometry/mesh")
        if mesh is None:
            continue
        origin = element.find("visual/origin")
        if origin is not None and any(float(v) for v in origin.get("xyz", "0 0 0").split() + origin.get("rpy", "0 0 0").split()):
            raise ValueError(f"{path}: link {element.get('name')} has a visual origin offset (not supported)")
        meshes[element.get("name")] = _resolve_mesh(path, mesh.get("filename"))
        scales[element.get("name")] = np.array([float(v) for v in mesh.get("scale", "1 1 1").split()])
    return UrdfModel(
        path=path,
        root=roots[0],
        links=tuple([roots[0]] + [j.child for j in ordered]),
        joints=tuple(ordered),
        meshes=meshes,
        mesh_scales=scales,
    )


def link_mesh_mm(model: UrdfModel, link: str) -> tuple[np.ndarray, np.ndarray]:
    """``link``'s visual mesh in its link frame, in mm: (vertices N x 3, faces M x 3)."""
    vertices, faces = read_stl(model.meshes[link])
    return vertices * model.mesh_scales[link] * 1000.0, faces


def find_marvin_urdf(urdf_root: str | Path, arm: str) -> Path:
    """The URDF of ``arm`` ('left'/'right') under a vendor model folder such as
    ``.../URDF/Marvin M6-CCS-696-urdf_V4.0``."""
    side = URDF_SIDE[arm]
    found = sorted(Path(urdf_root).glob(f"*-S-{side}-*/urdf/*.urdf"))
    if len(found) != 1:
        raise FileNotFoundError(f"expected one {arm} arm URDF under {urdf_root}, found {[str(p) for p in found]}")
    return found[0]


def flange_from_link7(kinematics, arm: str, model: UrdfModel) -> np.ndarray:
    """Fixed transform Link7 -> DH flange frame (4x4, mm), from the two models at the zero pose."""
    frames, _, _ = kinematics.chain_batch(arm, np.zeros((1, 7)))
    link7 = model.arm_link_poses(np.zeros(7))[model.links[-1]]
    return np.linalg.inv(link7) @ frames[0, 7]


def gripper_joint_value(open_pct: float) -> float:
    """Finger joint (m) of the gripper URDF for an opening in percent (100 = fully open = 0 m)."""
    return float(np.clip(1.0 - open_pct / 100.0, 0.0, 1.0)) * 0.05


def read_stl(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    """Binary STL -> (vertices N x 3 in the file's units, faces M x 3), with shared vertices merged."""
    data = Path(path).read_bytes()
    count = int(np.frombuffer(data[80:84], np.uint32)[0])
    if len(data) != 84 + 50 * count:
        raise ValueError(f"{path}: not a binary STL (ASCII STL is not supported)")
    records = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    corners = records["v"].reshape(-1, 3).astype(np.float64)
    vertices, inverse = np.unique(corners, axis=0, return_inverse=True)
    return vertices, inverse.reshape(-1, 3)


def decimate(vertices: np.ndarray, faces: np.ndarray, cell: float) -> tuple[np.ndarray, np.ndarray]:
    """Vertex-clustering simplification: merge vertices within ``cell`` (same units), drop
    collapsed and duplicate triangles. Coarse but dependency-free; good for display."""
    keys = np.floor(vertices / cell).astype(np.int64)
    _, cluster, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    cluster = cluster.reshape(-1)
    merged = np.zeros((len(counts), 3))
    np.add.at(merged, cluster, vertices)
    merged /= counts[:, None]
    tri = cluster[faces]
    tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
    first = np.unique(np.sort(tri, axis=1), axis=0, return_index=True)[1]
    tri = tri[np.sort(first)]  # one copy of each triangle, original winding
    used, remap = np.unique(tri, return_inverse=True)
    return merged[used], remap.reshape(-1, 3)


def _resolve_mesh(urdf_path: Path, filename: str) -> Path:
    """``package://<pkg>/<rel>`` -> <package root>/<rel>, the package root being the URDF's
    parent's parent (``<pkg>/urdf/x.urdf``); the vendor's folder names differ from <pkg>."""
    if filename.startswith("package://"):
        rel = filename[len("package://") :].split("/", 1)[1]
        return urdf_path.parent.parent / rel
    return (urdf_path.parent / filename).resolve()


def _rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    c, s, t = np.cos(angle), np.sin(angle), 1.0 - np.cos(angle)
    out = np.eye(4)
    out[:3, :3] = [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]
    return out
