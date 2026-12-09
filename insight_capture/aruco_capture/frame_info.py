"""The pose frame of an exported dataset, as data (info.json "frame").

info.json keeps its "coordinate_frame" sentence (appending compares it);
"frame" says the same in fields a program can use:

    name                    robot_base | head_gravity | table_marker
    W_R_frame               3x3, rows; column j = the frame's j-th axis in the
                            robot base frame W, snapped to the nearest axes
                            (null when unknown). p_W = W_R_frame p + origin.
    yaw                     fixed | per_session | unknown
    origin                  where the frame's origin is (ORIGINS)
    shared_across_sessions  one physical frame for every session or not
    tool_convention         umi_v1 | legacy
    tool_R                  {left, right}: 3x3, the exported gripper axes in
                            the umi_v1 axes (identity when they follow it)
    gripper_width           what the gripper column measures

Each session's exact placement in W is in manifest.json source_datasets[].frame
(W_from_frame, 4x4, or null when it cannot be known).

W: x right, y forward, z up; origin midway between the two arm bases.
head_gravity: z up (against gravity), y = the head camera's optical axis
projected onto the horizontal plane, x = y x z (right); hand-held (Insight9
VIO) and teleop (gimbal pan / tilt) alike, origin at the head's physical IMU
at the first synchronized head frame (the VIO pose origin is taken as the
physical IMU: camera_frames.USE_PHYSICAL_IMU_EXTRINSIC).
"""

import numpy as np
from scipy.spatial.transform import Rotation

NAMES = ("robot_base", "head_gravity", "table_marker")
ORIGINS = {
    "arm_bases_midpoint": "midway between the two arm bases, at their height",
    "head_imu_first_frame": "the head's physical IMU at the first synchronized head frame",
    "marker_center": "the centre of the table ArUco marker",
}
TOOL_CONVENTION = "umi_v1"
TOOL_AXES = (
    "gripper level with the fingers pointing forward: x right (the jaws open along x), "
    "y forward (along the fingers), z up; origin midway between the fingertips"
)
GRIPPER_WIDTH = "distance between the two finger roots, m (0 = closed)"
# What gives the umi_v1 axes (2026-12-03): hand-held, capture.json tcp turns
# the cube axes +90 deg about x; teleop, rotate_to_model on the robot tip.
UMI_TCP_XYZW = (np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5))
UMI_ROTATE_TO_MODEL_DEG = (90.0, -90.0, 0.0)

# The export page's frame choices (and their meaning), shared with the API.
EXPORT_CHOICES = [
    {
        "value": "head",
        "label": "IMU 原点（头部坐标系 head_gravity）",
        "description": (
            "原点在第一帧头部物理 IMU（和云台几何算的是同一点）；z 朝上（重力反方向）、y 为头部相机光轴的水平方向、x 朝右。"
            "手持（Insight9 VIO）和遥操作（云台角）一致，手持的水平角取 0，轴向与 W 相同；"
            "用桌面码的录制在桌面码坐标系（原点在码中心）；每条录制各自一个坐标系"
        ),
    },
    {
        "value": "robot_base",
        "label": "机器人 W 系原点（机器人基座坐标系 robot_base）",
        "description": (
            "x 朝右、y 朝前、z 朝上，原点在两臂基座中点；遥操作用机械臂自己的指尖位姿，"
            "手持按第一帧俯仰角把头部 IMU 放到机器人云台上对应的位置（水平角取 0）；所有录制共用"
        ),
    },
]
SUMMARY = {
    "tool": f"夹爪轴 {TOOL_CONVENTION}：夹爪水平、手指朝前时 x 右（两爪沿 x 张开）、y 前（手指方向）、z 上，原点在两指尖中点",
    "gripper": "开合度：两指指根距离（m，0 = 合拢）",
    "fields": "info.json 的 frame 字段给出坐标系名称、相对 W 的轴向矩阵 W_R_frame、原点和夹爪约定；"
              "manifest.json 每条录制另有它在 W 中的 4×4 位姿 W_from_frame",
}


def snap_axes(rotation):
    """The signed permutation nearest a rotation: which W axis each of the
    frame's axes points along. Falls back to the matrix rounded to 3 places
    when two axes would land on the same W axis."""
    rotation = np.asarray(rotation, float)
    snapped = np.zeros((3, 3))
    for j in range(3):
        i = int(np.argmax(np.abs(rotation[:, j])))
        snapped[i, j] = np.sign(rotation[i, j])
    if sorted(np.flatnonzero(snapped.any(1))) != [0, 1, 2]:
        return clean(rotation, 3)
    return clean(snapped, 0)


def clean(matrix, places=6):
    """Rounded nested lists without -0.0."""
    value = np.round(np.asarray(matrix, float), places) + 0.0
    if places == 0:
        value = value.astype(int)
    return value.tolist()


def intrinsic_xyz(angles_deg):
    return Rotation.from_euler("XYZ", np.asarray(angles_deg, float), degrees=True).as_matrix()


def tool_rotations(meta, teleop_mode):
    """{left, right}: the exported gripper axes in the umi_v1 axes."""
    result = {}
    for side in ("left", "right"):
        if teleop_mode:
            angles = ((meta.get("teleop") or {}).get("rotate_to_model_deg") or {}).get(side, UMI_ROTATE_TO_MODEL_DEG)
            actual, umi = intrinsic_xyz(angles), intrinsic_xyz(UMI_ROTATE_TO_MODEL_DEG)
        else:
            tcp = ((meta.get("config") or {}).get("tcp") or {}).get(f"gripper_{side}") or {}
            actual = Rotation.from_quat(tcp.get("rotation_xyzw", (0, 0, 0, 1))).as_matrix()
            umi = Rotation.from_quat(UMI_TCP_XYZW).as_matrix()
        result[side] = clean(umi.T @ actual, 4)
    return result


def describe(name, export_choice, origin, W_R_frame, yaw, shared, tool_R):
    """info.json "frame"."""
    if name not in NAMES or origin not in ORIGINS:
        raise ValueError(f"unknown frame {name} / origin {origin}")
    identity = all(np.allclose(r, np.eye(3), atol=1e-3) for r in tool_R.values())
    return {
        "name": name,
        "export_choice": export_choice,
        "W_R_frame": None if W_R_frame is None else snap_axes(W_R_frame),
        "yaw": yaw,
        "origin": origin,
        "origin_description": ORIGINS[origin],
        "shared_across_sessions": bool(shared),
        "tool_convention": TOOL_CONVENTION if identity else "legacy",
        "tool_axes": TOOL_AXES,
        "tool_R": tool_R,
        "gripper_width": GRIPPER_WIDTH,
        "matrix_convention": (
            "W_R_frame columns are the frame's x, y, z axes in W, snapped to the nearest axes; "
            "manifest.json source_datasets[].frame.W_from_frame is each session's exact 4x4 W <- frame"
        ),
    }


def export_choice_of(info):
    """head / robot_base for a dataset's info.json (older ones from the sentence)."""
    frame = (info or {}).get("frame") or {}
    if frame.get("export_choice"):
        return frame["export_choice"]
    return "robot_base" if str((info or {}).get("coordinate_frame", "")).startswith("robot base frame W") else "head"

