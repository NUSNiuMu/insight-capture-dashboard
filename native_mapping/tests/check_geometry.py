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

    def match(self, left, right):
        time.sleep(self.delay)
        tag = int(right[0, 0])
        self.calls.append(tag)
        n = len(self.query)
        return (self.query, self.references[tag][:n], np.zeros((n, 256), np.float32),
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
                    assert result["localization_ready"] == (scenario == "isolated_first" and i >= 5), result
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
            errors = {}
            for camera in (2, 3):
                truth = np.eye(4)
                truth[:3, :3] = Rotation.from_euler("xyz", [3, -5, 7], degrees=True).as_matrix()
                truth[:3, 3] = [.12 * (camera - 1), -.03, .02]
                odom = np.eye(4)
                odom[:3, 3] = [15, -8, 3]
                matcher.query = pixels(truth, camera)
                result = client.request("localize", stamp_ns=8_000_000_000, tracking_epoch=0,
                                        camera_id=camera, odom_from_imu=odom.tolist(), images=[image],
                                        search_budget_ms=1,
                                        arrays=[pixels(truth, camera), descriptors])
                assert result["localized"] and result["verified_relocalization"], result
                assert result["reference_attempts"] >= 2
                actual = np.asarray(result["map_from_imu"])
                position = np.linalg.norm(actual[:3, 3] - truth[:3, 3])
                angle = Rotation.from_matrix(truth[:3, :3].T @ actual[:3, :3]).magnitude()
                assert position < .0001 and angle < .0001, (position, angle)
                errors[camera] = dict(position_mm=position * 1000, angle_deg=np.degrees(angle))
                accepted = client.request("accept", camera_id=camera,
                                          stamp_ns=8_000_000_000, tracking_epoch=0)
                assert accepted["accepted"]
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
            client.close()
            print(json.dumps({"geometry": errors, "reset": "passed"}))
        finally:
            server.shutdown()
            server.server_close()
            worker.join()
            process.terminate()
            process.wait(timeout=5)


if __name__ == "__main__":
    main()
