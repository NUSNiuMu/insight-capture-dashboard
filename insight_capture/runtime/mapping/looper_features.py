"""The single SuperPoint/SuperGlue frontend used by LooperVIO mapping."""
import cv2
import numpy as np

from .stereo_refinement import refine_stereo_matches


def stereo_arrays(left, right, matches):
    refined = refine_stereo_matches(left, right, matches)
    a, b = refined.left_points, refined.right_points
    keep = (np.abs(a[:, 1] - b[:, 1]) <= 1.) & (a[:, 0] - b[:, 0] >= .5)
    return tuple(np.asarray(x, np.float32) for x in
                 (a[keep], b[keep], refined.descriptors[keep]))


def align_wrist(image, odom, model, head_up, mask_height_ratio):
    """Roll the rectified query about its optical centre, keeping the same K."""
    original = image, odom, None, 0.
    if model is None or head_up is None:
        return original
    extrinsic = np.asarray(model["imu_from_camera"])
    up = (odom @ extrinsic)[2, :2]
    # Looking along gravity makes roll unobservable. Small rotations do
    # not justify resampling the image or losing the corners.
    if min(np.linalg.norm(up), np.linalg.norm(head_up)) < .35:
        return original
    angle = np.arctan2(head_up[0] * up[1] - head_up[1] * up[0], head_up @ up)
    if abs(angle) < np.deg2rad(25.):
        return original
    fx, fy, cx, cy = model["intrinsics"]
    k = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
    rotation = np.eye(4)
    c, s = np.cos(angle), np.sin(angle)
    rotation[:2, :2] = [[c, -s], [s, c]]
    warp = (k @ rotation[:3, :3].T @ np.linalg.inv(k))[:2]
    rows = int(np.ceil(image.shape[0] * (1. - mask_height_ratio)))
    query = cv2.warpAffine(image[:rows], warp, image.shape[::-1])
    # Both poses passed to the solver use the virtual view. The factor
    # E R E^-1 cancels in map_from_imu @ inv(odom), including the lever arm.
    virtual = odom @ extrinsic @ rotation @ np.linalg.inv(extrinsic)
    return query, virtual, cv2.invertAffineTransform(warp), float(np.rad2deg(angle))


def query_arrays(pixels, descriptors, image_height, mask_height_ratio, *, source_from_query=None, width=None):
    height = image_height * (1. - mask_height_ratio)
    if source_from_query is None:
        keep = pixels[:, 1] < height
    else:
        # Reject synthetic borders and the physical gripper in sensor
        # coordinates, while retaining query coordinates for SuperGlue.
        source = pixels @ source_from_query[:, :2].T + source_from_query[:, 2]
        keep = ((source >= 7.) & (source < np.array([width, height]) - 7.)).all(axis=1)
    return (np.asarray(pixels[keep], np.float32),
            np.asarray(descriptors[keep], np.float32))
