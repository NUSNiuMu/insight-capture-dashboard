"""Real mapping, BA and localization with known correspondences, without ROS or a GPU."""
import argparse
import json
import os
from pathlib import Path
import socketserver
import subprocess
import tempfile
import threading
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from insight_capture.runtime.mapping.looper_backend import LooperBackend
from insight_capture.runtime.mapping.superglue_worker import InferenceServer


class Correspondences:
    """Only the network is simulated. Pixel identities still go through native IPC."""

    def __init__(self):
        self.references = {}
        self.calls = []
        self.delay = 0.
        self.repeat = False
        self.miss_on = 0
        self.split = False
        self.scramble = 0

    def match(self, left, right):
        if self.miss_on:
            self.miss_on -= 1
            if not self.miss_on:
                return (self.query[:0], self.query[:0], np.empty((0, 256), np.float32),
                        np.empty(0, np.float32), 0, 0)
        time.sleep(self.delay)
        tag = int(right[0, 0])
        self.calls.append(tag)
        n = len(self.query)
        refs = self.references[tag][:n]
        query = self.query
        if self.split:
            # Use disjoint groups of query pixels for the two references.
            side = (len(self.calls) - 1) % 2
            query, refs = query[side::2], refs[side::2]
            n = len(query)
        if self.repeat:
            refs = refs[np.arange(n) % 8]
        if self.scramble:
            self.scramble -= 1
            refs = np.roll(refs, 13, axis=0)
        return (query, refs, np.zeros((n, 256), np.float32),
                np.ones(n, np.float32), n, n)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", type=Path)
    args = parser.parse_args()
    rng = np.random.default_rng(73)
    points = rng.uniform([-.5, -.6, 1.2], [.5, .6, 2.0], (250, 3))
    descriptors = rng.uniform(size=(len(points), 256)).astype(np.float32)
    descriptors /= np.linalg.norm(descriptors, axis=1, keepdims=True)
    models = []
    for index in range(4):
        E = np.eye(4)
        E[0, 3] = .1 if index == 1 else 0
        models.append(dict(width=544, height=640, intrinsics=[306., 306., 272., 320.],
                           imu_from_camera=E.tolist()))
    image = np.zeros((640, 544), np.uint8)

    def pixels(pose, camera):
        T = pose @ np.asarray(models[camera]["imu_from_camera"])
        xyz = (points - T[:3, 3]) @ T[:3, :3]
        return (xyz[:, :2] / xyz[:, 2:] * 306 + [272, 320]).astype(np.float32)

    with tempfile.TemporaryDirectory() as directory:
        sock = Path(directory) / "mapping.sock"
        matcher = Correspondences()
        endpoint = str(Path(directory) / "fixture.sock")
        inference = InferenceServer(Path(endpoint), matcher)

        class Handler(socketserver.BaseRequestHandler):
            def handle(self):
                inference._serve_one(self.request)

        server = socketserver.UnixStreamServer(endpoint, Handler)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        process = subprocess.Popen([str(args.binary), str(sock)], stdout=subprocess.PIPE, text=True,
                                   env=dict(os.environ, INSIGHT_SUPERGLUE_SOCKET=endpoint))
        try:
            assert process.stdout.readline().strip() == "ready", "backend startup failed"
            client = LooperBackend(sock)
            client.request("initialize", cameras=models)
            empty = client.request("map", stamp_ns=500_000_000,
                                   odom_from_imu=np.eye(4).tolist(), images=[image, image],
                                   arrays=[np.empty((0, 2), np.float32), np.empty((0, 2), np.float32),
                                           np.empty((0, 256), np.float32)])
            assert not empty["mapped"] and empty["keyframes"] == 0, empty
            # Frame zero is outside the new covisibility component. Neither
            # frame zero nor an external fixed keyframe is visible from it.
            for scenario in ("isolated_first", "no_overlap"):
                client.request("reset")
                for i in range(8):
                    pose = np.eye(4)
                    pose[:3, :3] = Rotation.from_euler("z", 8, degrees=True).as_matrix()
                    pose[:3, 3] = [.1 + .002 * i, -.04, .02]
                    features = -descriptors if i == 0 else descriptors
                    if scenario == "no_overlap":
                        features = rng.choice([-1., 1.], descriptors.shape).astype(np.float32) / 16.
                    result = client.request("map", stamp_ns=(i+1)*500_000_000,
                                            odom_from_imu=pose.tolist(), images=[image, image],
                                            arrays=[pixels(pose, 0), pixels(pose, 1), features])
                    assert result["landmarks"] <= result["multiview_landmarks"] <= result["raw_landmarks"]
                    np.testing.assert_allclose(result["map_from_imu"], pose, atol=1e-4)
                    assert result["localization_ready"] == (scenario == "isolated_first" and i >= 3), result
                    assert result["required_landmarks"] == 10
                    if scenario == "no_overlap":
                        assert result["landmarks"] == 0
            client.request("reset")
            for i in range(12):
                pose = np.eye(4)
                pose[0, 3] = i * .002
                image[0, 0] = i
                matcher.references[i] = pixels(pose, 0)
                result = client.request("map", stamp_ns=1_000_000_000 + i * 500_000_000,
                                        odom_from_imu=pose.tolist(), images=[image, image],
                                        arrays=[pixels(pose, 0), pixels(pose, 1), descriptors])
                assert result["localization_ready"] == (i >= 2), result
            assert result["landmarks"] >= 40, result
            geometry = client.request("geometry")["arrays"]
            assert geometry[0].shape[1] == 259 and len(geometry[0]) >= 40
            assert geometry[1].shape[1] == 5
            # An unsuccessful live search must yield to the head and then
            # try the next rank on a new image. Offline search remains exhaustive.
            matcher.delay = .005
            matcher.query = np.empty((0, 2), np.float32)
            for offset in (0, 1):
                miss = client.request("localize", stamp_ns=7_000_000_000+offset, tracking_epoch=0,
                                      camera_id=2, odom_from_imu=pose.tolist(), images=[image],
                                      arrays=[pixels(pose, 2), descriptors], search_budget_ms=1,
                                      reference_offset=offset)
                assert not miss["localized"] and miss["reference_attempts"] == 1, miss
                assert miss["next_reference"] == offset + 1, miss
                assert miss["match_failure"] == "insufficient_correspondences"
            assert len(set(matcher.calls)) == 2
            probe = dict(camera_id=2, tracking_epoch=0, odom_from_imu=pose.tolist(), images=[image],
                         descriptor_precheck=True, verify_reprojection=True)
            calls = len(matcher.calls)
            clear = client.request("localize", stamp_ns=7_010_000_000, **probe,
                                   arrays=[pixels(pose, 2), descriptors])
            assert clear["localized"] and clear["verified_relocalization"] and clear["direct_descriptors"], clear
            assert clear["descriptor_attempts"] == clear["reference_attempts"] >= 2
            assert len(matcher.calls) == calls
            np.testing.assert_allclose(clear["map_from_imu"], pose, atol=1e-4)
            # Ambiguous descriptors cannot produce distinct landmarks. The
            # expensive fallback still advances from its own starting rank.
            flat = np.broadcast_to(descriptors[0], descriptors.shape).copy()
            weak = client.request("localize", stamp_ns=7_020_000_000, **probe,
                                  arrays=[pixels(pose, 2), flat], search_budget_ms=1, reference_offset=1)
            assert not weak["localized"] and not weak["direct_descriptors"], weak
            assert weak["descriptor_attempts"] > 0 and weak["next_reference"] == 2
            assert len(matcher.calls) == calls + 1
            # A visual-only request must use the learned matcher even when
            # the descriptors would give a good pose.
            mono = client.request("localize", stamp_ns=7_030_000_000,
                                  **dict(probe, verify_reprojection=False),
                                  arrays=[pixels(pose, 2), descriptors], search_budget_ms=1)
            assert not mono["localized"] and not mono["descriptor_attempts"], mono
            # A promising first view can disappear before the next exposure.
            # A VIO wrist without an anchor gets one more rank. A successful
            # rank still has its normal independent verification opportunity.
            matcher.query = pixels(pose, 2)
            for i, (vio, bad, attempts, found) in enumerate((
                    (True, 1, 3, True), (True, 2, 2, False), (False, 1, 1, False))):
                matcher.scramble = bad
                initial = client.request("localize", stamp_ns=7_040_000_000+i,
                                         **dict(probe, verify_reprojection=vio, descriptor_precheck=False),
                                         arrays=[matcher.query, descriptors], search_budget_ms=1)
                assert initial["reference_attempts"] == attempts and initial["best_support"] >= 20, initial
                assert initial["localized"] == found, initial
                if found:
                    assert initial["verified_relocalization"], initial
                    np.testing.assert_allclose(initial["map_from_imu"], pose, atol=1e-4)
                else:
                    assert initial["next_reference"] == attempts, initial
            # Identical noisy inputs must be invariant to PnP draws made by
            # the other wrist. Retain outliers to exercise robust sampling.
            noisy = pixels(pose, 2)[:52].copy()
            noisy += np.random.default_rng(34).normal(0., 1.1, noisy.shape).astype(np.float32)
            noisy[::5, 0] += 17.
            solutions = []
            for camera_id in (2, 3, 2, 2):
                matcher.query = noisy
                sample = client.request("localize", stamp_ns=7_040_000_000,
                                        **dict(probe, camera_id=camera_id),
                                        arrays=[noisy, -descriptors[:len(noisy)]])
                assert sample["localized"] and not sample["direct_descriptors"], sample
                assert sample["descriptor_attempts"] and sample["inliers"] >= 20
                if camera_id == 2:
                    solutions.append(sample["map_from_imu"])
            for solution in solutions[1:]:
                np.testing.assert_allclose(solution, solutions[0], rtol=0., atol=1e-8)
            # Learned correspondences survive a change of camera appearance
            # even if a fresh L2 search cannot associate the wrist descriptors.
            matcher.query = pixels(pose, 2)
            cross = client.request("localize", stamp_ns=7_100_000_000, tracking_epoch=0,
                                   camera_id=2, odom_from_imu=pose.tolist(), images=[image],
                                   arrays=[matcher.query, -descriptors])
            assert cross["localized"] and cross["inliers"] >= 40, cross
            np.testing.assert_allclose(cross["map_from_imu"], pose, atol=1e-4)
            # A quick empty result followed by a slow solution also needs
            # a chance to verify. A visual-only wrist cannot use a single pose.
            matcher.miss_on, matcher.delay = 1, .21
            late = client.request("localize", stamp_ns=7_150_000_000, tracking_epoch=0,
                                  camera_id=2, odom_from_imu=pose.tolist(), images=[image],
                                  arrays=[matcher.query, descriptors], search_budget_ms=200)
            assert late["verified_relocalization"] and late["reference_attempts"] == 3, late
            matcher.delay = .005
            # If the second reference misses, only a visual-only request can
            # spend its remaining validity window looking for a third one.
            for extra, attempts in ((0, 2), (900, 3)):
                matcher.miss_on = 2
                pair = client.request("localize", stamp_ns=7_160_000_000+extra, tracking_epoch=0,
                                      camera_id=2, odom_from_imu=pose.tolist(), images=[image],
                                      arrays=[matcher.query, descriptors], search_budget_ms=1,
                                      verification_budget_ms=extra)
                assert pair["reference_attempts"] == attempts and pair["localized"], pair
                assert pair["verified_relocalization"] == bool(extra), pair
            matcher.split = True
            for enabled, count, axis, delta, expected in (
                    (False, 48, 2, .011, False), (True, 48, 2, .011, True),
                    (True, 32, 2, .011, False), (True, 48, 0, .011, False),
                    (True, 48, 2, .035, False)):
                # Depth uncertainty can leave two disjoint sets consistent
                # in pixel space. A sideways error fails the reciprocal check.
                shifted = pose.copy()
                shifted[axis, 3] += delta
                if axis == 0:
                    shifted[:3, :3] = Rotation.from_euler("y", .45, degrees=True).as_matrix()
                matcher.calls.clear()
                matcher.query = pixels(pose, 2)[:count]
                matcher.query[1::2] = pixels(shifted, 2)[1:count:2]
                pair = client.request("localize", stamp_ns=7_170_000_000, tracking_epoch=0,
                                      camera_id=2, odom_from_imu=pose.tolist(), images=[image],
                                      arrays=[matcher.query, -descriptors[:count]], search_budget_ms=1,
                                      verify_reprojection=enabled)
                assert pair["localized"] and pair["reference_attempts"] == 2, pair
                assert pair["mutual_reprojection"] == pair["verified_relocalization"] == expected, pair
            matcher.split = False
            matcher.query = pixels(pose, 2)
            matcher.repeat = True
            repeated = client.request("localize", stamp_ns=7_200_000_000, tracking_epoch=0,
                                      camera_id=2, odom_from_imu=pose.tolist(), images=[image],
                                      arrays=[matcher.query, descriptors])
            assert not repeated["localized"] and repeated["best_support"] <= 8, repeated
            matcher.repeat = False
            errors = {}
            texture = cv2.GaussianBlur(rng.integers(0, 256, image.shape, dtype=np.uint8), (3, 3), 0)
            for camera in (2, 3):
                truth = np.eye(4)
                truth[:3, :3] = Rotation.from_euler("xyz", [3, -5, 7], degrees=True).as_matrix()
                truth[:3, 3] = [.12 * (camera - 1), -.03, .02]
                odom = np.eye(4)
                odom[:3, 3] = [15, -8, 3]
                matcher.query = pixels(truth, camera)
                result = client.request("localize", stamp_ns=8_000_000_000, tracking_epoch=0,
                                        camera_id=camera, odom_from_imu=odom.tolist(), images=[texture],
                                        search_budget_ms=1,
                                        arrays=[pixels(truth, camera), descriptors])
                assert result["localized"] and result["verified_relocalization"], result
                assert 0 < result["translation_sigma_m"] < .02, result
                assert 0 < result["rotation_sigma_rad"] < .02, result
                assert result["reference_attempts"] >= 2
                actual = np.asarray(result["map_from_imu"])
                position = np.linalg.norm(actual[:3, 3] - truth[:3, 3])
                angle = Rotation.from_matrix(truth[:3, :3].T @ actual[:3, :3]).magnitude()
                assert position < .0001 and angle < .0001, (position, angle)
                errors[camera] = dict(position_mm=position * 1000, angle_deg=np.degrees(angle))
                accepted = client.request("accept", camera_id=camera,
                                          stamp_ns=8_000_000_000, tracking_epoch=0)
                assert accepted["accepted"]
            # An already anchored wrist still yields after a failed first
            # reference, even when many image features correspond.
            matcher.scramble = 1
            anchored = client.request("localize", stamp_ns=8_010_000_000, tracking_epoch=0,
                                      camera_id=3, odom_from_imu=odom.tolist(), images=[texture],
                                      verify_reprojection=True, search_budget_ms=1,
                                      arrays=[matcher.query, descriptors])
            assert not anchored["localized"] and anchored["reference_attempts"] == 1, anchored
            assert anchored["best_support"] >= 20 and anchored["next_reference"] == 1, anchored
            # A fresh wrist image can reobserve accepted 3D landmarks even
            # if no cross-camera reference is available. Deliberately bias
            # the VIO prediction to check that pixels determine the result.
            matcher.query = np.empty((0, 2), np.float32)
            matcher.calls.clear()
            target = truth.copy()
            target[:3, :3] = truth[:3, :3] @ Rotation.from_euler("z", .6, degrees=True).as_matrix()
            moved = cv2.warpAffine(texture, cv2.getRotationMatrix2D((272, 320), .6, 1.), (544, 640))
            predicted = odom.copy()
            predicted[0, 3] += .012
            tracker = dict(camera_id=3, odom_from_imu=predicted.tolist(), images=[moved],
                           arrays=[pixels(target, 3), descriptors], track_landmarks=True)
            probe = {k: v for k, v in tracker.items() if k != "arrays"}
            live = client.request("localize", stamp_ns=8_250_000_000, tracking_epoch=0, **probe)
            assert live["localized"] and not live["verified_relocalization"], live
            assert live["match_method"] == "landmark_tracking" and not matcher.calls, live
            np.testing.assert_allclose(live["map_from_imu"], target, atol=.001)
            rotated = truth.copy()
            turn = Rotation.from_euler("z", 18., degrees=True).as_matrix()
            rotated[:3, :3] = truth[:3, :3] @ turn
            predicted = odom.copy()
            predicted[:3, :3] = odom[:3, :3] @ turn
            spin = cv2.warpAffine(texture, cv2.getRotationMatrix2D((272, 320), 18., 1.), (544, 640))
            spinning = dict(tracker, images=[spin], odom_from_imu=predicted.tolist())
            fast = client.request("localize", stamp_ns=8_750_000_000, tracking_epoch=0, **spinning)
            assert fast["match_method"] == "landmark_tracking" and not matcher.calls, fast
            np.testing.assert_allclose(fast["map_from_imu"], rotated, atol=.001)
            for stamp, epoch in ((8_000_000_000, 0), (8_250_000_000, 1), (9_500_000_000, 0)):
                miss = client.request("localize", stamp_ns=stamp, tracking_epoch=epoch, **tracker)
                assert not miss["localized"] and miss["reference_attempts"] == 5, miss
            # Same timestamp and VIO, but no matching current pixels.
            unrelated = dict(tracker, images=[image])
            miss = client.request("localize", stamp_ns=8_300_000_000, tracking_epoch=0, **unrelated)
            assert not miss["localized"] and miss["reference_attempts"] == 5, miss
            masked = client.request("localize", stamp_ns=8_350_000_000, tracking_epoch=0,
                                    gripper_mask_height_ratio=.9, **tracker)
            assert not masked["localized"] and masked["reference_attempts"] == 5, masked
            matcher.query = pixels(truth, 2)
            pending = client.request("localize", stamp_ns=8_500_000_000, tracking_epoch=0,
                                     camera_id=2, odom_from_imu=odom.tolist(), images=[image],
                                     arrays=[pixels(truth, 2), descriptors])
            assert pending["localized"], pending
            pose = np.eye(4)
            pose[0, 3] = .024
            image[0, 0] = 12
            matcher.references[12] = pixels(pose, 0)
            updated = client.request("map", stamp_ns=7_000_000_000,
                                     odom_from_imu=pose.tolist(), images=[image, image],
                                     arrays=[pixels(pose, 0), pixels(pose, 1), descriptors])
            assert updated["map_revision"] == 13
            assert {r["camera_id"] for r in updated["wrist_updates"]} == {2, 3}
            assert all(r["localized"] and r["map_revision"] == 13
                       for r in updated["wrist_updates"]), updated
            assert all(r["source_ns"] == 8_000_000_000 for r in updated["wrist_updates"])
            # Even a chain of successful and accepted patch measurements
            # needs a fresh independent reference after two seconds.
            before = len(matcher.calls)
            for stamp in (8_750_000_000, 9_500_000_000):
                tracked = client.request("localize", stamp_ns=stamp, tracking_epoch=0, **probe)
                assert tracked["localized"] and tracked["track_until_ns"] == min(
                    10_000_000_000, stamp + 1_000_000_000), tracked
                client.request("accept", camera_id=3, stamp_ns=stamp, tracking_epoch=0)
            expired = client.request("localize", stamp_ns=10_000_000_001, tracking_epoch=0, **probe)
            assert expired["needs_features"] and not expired["localized"]
            assert len(matcher.calls) == before
            bad_pixels = rng.uniform([0, 0], [544, 512], (len(points), 2)).astype(np.float32)
            matcher.query = bad_pixels
            rejected = client.request("localize", stamp_ns=8_500_000_000, camera_id=2,
                                      odom_from_imu=odom.tolist(), images=[image],
                                      arrays=[bad_pixels, descriptors])
            assert not rejected["localized"] and rejected["reference_attempts"] == 5, rejected
            assert rejected["match_failure"] == "geometry_rejected", rejected
            # Five near-identical signatures would occupy the entire old shortlist.
            # Each frame has only eight observations, below the ten-inlier floor.
            matcher.delay = 0.
            for i in range(13, 18):
                image[0, 0] = i
                pose[0, 3] = i * .002
                matcher.references[i] = pixels(pose, 0)[:8]
                sparse = client.request("map", stamp_ns=1_000_000_000 + i * 500_000_000,
                                        odom_from_imu=pose.tolist(), images=[image, image],
                                        arrays=[pixels(pose, 0)[:8], pixels(pose, 1)[:8], descriptors[:8]])
                assert sparse["mapped"] and sparse["localization_ready"], sparse
            matcher.calls.clear()
            too_few = client.request("localize", stamp_ns=10_000_000_000, camera_id=2,
                                     odom_from_imu=odom.tolist(), images=[image],
                                     arrays=[bad_pixels[:8], descriptors[:8]])
            assert too_few["match_failure"] == "insufficient_query_features" and not matcher.calls
            matcher.query = np.empty((0, 2), np.float32)
            miss = client.request("localize", stamp_ns=10_500_000_000, camera_id=2,
                                  odom_from_imu=odom.tolist(), images=[image],
                                  arrays=[bad_pixels[:16], np.tile(descriptors[:8], (2, 1))])
            assert miss["reference_attempts"] == 5 and max(matcher.calls) < 13, (miss, matcher.calls)
            result = client.request("reset")
            assert result["keyframes"] == result["landmarks"] == result["raw_landmarks"] == 0
            assert result["map_revision"] == 0
            matcher.calls.clear()
            early = client.request("localize", stamp_ns=500_000_000, camera_id=2,
                                   odom_from_imu=odom.tolist(), images=[image],
                                   arrays=[bad_pixels, descriptors])
            assert early["reason"] == "map_not_ready" and not matcher.calls, early
            pose = np.eye(4)
            rebuilt = client.request("map", stamp_ns=1_000_000_000,
                                      odom_from_imu=pose.tolist(), images=[image, image],
                                      arrays=[pixels(pose, 0), pixels(pose, 1), descriptors])
            assert rebuilt["keyframes"] == 1 and rebuilt["raw_landmarks"] > 0, rebuilt
            assert rebuilt["map_revision"] == 1 and not rebuilt["wrist_updates"]
            # Change descriptor appearance while keeping the same stereo
            # geometry. Then break only the right-eye depth constraint.
            sequence = []
            for _ in range(7):
                f = descriptors + rng.normal(0, .52 / 16, descriptors.shape).astype(np.float32)
                sequence.append(f / np.linalg.norm(f, axis=1, keepdims=True))
            support = []
            for disparity_step in (0, 4):
                client.request("reset")
                for i, features in enumerate(sequence):
                    pose[0, 3] = i * .005
                    right = pixels(pose, 1)
                    right[:, 0] -= disparity_step * i
                    result = client.request("map", stamp_ns=(i+1)*500_000_000,
                                            odom_from_imu=pose.tolist(), images=[image, image],
                                            arrays=[pixels(pose, 0), right, features])
                support.append(result["landmarks"])
                if not disparity_step:
                    landmarks = client.request("geometry")["arrays"][0][:, :3]
                    errors_3d = np.linalg.norm(landmarks[:, None, :] - points, axis=2)
                    assert len(set(errors_3d.argmin(axis=1))) >= 240
                    assert np.max(errors_3d.min(axis=1)) < .001
            assert support[0] >= 240 and support[1] == 0, support
            client.close()
            print(json.dumps({"geometry": errors, "stereo_support": support, "reset": "passed"}))
        finally:
            server.shutdown()
            server.server_close()
            worker.join()
            process.terminate()
            process.wait(timeout=5)


if __name__ == "__main__":
    main()
