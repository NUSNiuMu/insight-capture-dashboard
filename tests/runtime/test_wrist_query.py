"""A virtual search view must not move the wrist in either coordinate system."""

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from insight_capture.runtime.mapping.looper_features import align_wrist, query_arrays
from insight_capture.runtime.mapping.mono_wrist import wrist_rectification


@pytest.mark.parametrize("pitch", [-25., 0., 25.])
def test_virtual_view_centre_matches_the_ray_sampled_from_the_physical_lens(pitch):
    k = np.array([[100., 0., 120.], [0., 100., 128.], [0., 0., 1.]])
    rotation = Rotation.from_euler("x", -pitch, degrees=True).as_matrix()
    _, maps, physical_from_query = wrist_rectification(k, np.zeros(4), rotation, (101, 121), focal_scale=.95)
    x, y = cv2.convertMaps(*maps, cv2.CV_32FC1)
    # For an equidistant lens a pitch of theta moves the centre by f*theta.
    assert x[60, 50] == pytest.approx(120., abs=.02)
    assert y[60, 50] == pytest.approx(128. - 100. * np.deg2rad(pitch), abs=.02)
    np.testing.assert_allclose(physical_from_query[:3, 2],
                               [0., -np.sin(np.deg2rad(pitch)), np.cos(np.deg2rad(pitch))], atol=1e-9)
    np.testing.assert_array_equal(physical_from_query[:3, 3], np.zeros(3))


def test_roll_preserves_optical_centre_and_sensor_mask_with_a_lever_arm():
    image = np.zeros((120, 100), np.uint8)
    image[60, 70] = 255
    image[90:] = 190
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = Rotation.from_euler("y", -90., degrees=True).as_matrix()
    extrinsic[:3, 3] = [.06, -.02, .015]
    odom = np.eye(4)
    odom[:3, 3] = [4., -6., 1.]
    model = dict(imu_from_camera=extrinsic.tolist(), intrinsics=[60., 45., 50., 60.])
    query, virtual, inverse, roll = align_wrist(image, odom, model, np.array([0., -1.]), .25)
    assert roll == pytest.approx(90.)
    assert query[45, 50] == 255
    assert query[60, 98] == 0  # The masked bottom edge rotated to the right.
    np.testing.assert_allclose((virtual @ extrinsic)[:3, 3], (odom @ extrinsic)[:3, 3], atol=1e-12)
    np.testing.assert_allclose((virtual @ extrinsic)[2, :2], [0., -1.], atol=1e-12)
    assert not np.allclose(virtual[:3, 3], odom[:3, 3])
    points = np.array([[50., 45.], [98., 60.], [50., 100.], [50., 86.]])
    desc = np.eye(4)
    pixels, features = query_arrays(points, desc, 120, .25, source_from_query=inverse, width=100)
    np.testing.assert_array_equal(pixels, points[[0, 3]])
    np.testing.assert_array_equal(features, desc[[0, 3]])


@pytest.mark.parametrize("head_up, wrist_pitch", [
    (None, 90.), ([0., .1], 90.), ([0., 1.], 5.), ([1., .1], -90.)])
def test_no_resampling_without_two_reliable_verticals_and_significant_roll(head_up, wrist_pitch):
    image, odom = np.zeros((80, 100), np.uint8), np.eye(4)
    odom[:3, :3] = Rotation.from_euler("y", wrist_pitch, degrees=True).as_matrix()
    model = dict(imu_from_camera=np.eye(4).tolist(), intrinsics=[60., 45., 50., 40.])
    view, virtual, warp, roll = align_wrist(
        image, odom, model, None if head_up is None else np.asarray(head_up), 0.)
    assert view is image and virtual is odom and warp is None and roll == 0.
