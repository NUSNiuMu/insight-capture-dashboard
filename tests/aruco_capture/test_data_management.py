import asyncio
import json
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer

from insight_capture.aruco_capture import lerobot_view, nas, rawdata
from insight_capture.aruco_capture.app import create_app


class NasPathTests(unittest.TestCase):
    def test_paths_stay_under_root(self):
        root = "/volume1/umi"
        self.assertEqual(nas.remote_path(root, ""), root)
        self.assertEqual(nas.remote_path(root, "rawdata/a"), "/volume1/umi/rawdata/a")
        self.assertEqual(nas.remote_path(root, "/rawdata//a/"), "/volume1/umi/rawdata/a")
        self.assertEqual(nas.remote_path(root, "x/../y"), "/volume1/umi/y")
        for bad in ("..", "../umi2", "a/../../etc", "../umi-other/x"):
            with self.assertRaises(nas.NasError):
                nas.remote_path(root, bad)

    def test_settings_validation(self):
        value = nas.check_settings({"host": "192.168.1.20", "user": "umi", "port": "2222", "root": "/volume1/umi/"})
        self.assertEqual((value["port"], value["root"], value["raw_dir"], value["dataset_dir_v21"]), (2222, "/volume1/umi", "RawData", "LerobotV2.1"))
        for body in (
            {"host": "a b"}, {"user": "bad user"}, {"port": 0}, {"root": "relative"}, {"root": "/"},
            {"raw_dir": "../x"}, {"host": "1.2.3.4; rm -rf /"},
        ):
            with self.assertRaises(nas.NasError, msg=body):
                nas.check_settings(body)
        with self.assertRaises(nas.NasError):
            nas.check_settings({"key": "id_missing"}, keys=["id_ed25519"])

    def test_listing_and_progress_parsing(self):
        entries, free = nas.parse_listing(
            "d\t4096\t1700000000.5\trawdata\nf\t12\t1700000001.0\tnote.txt\n"
            "f\t1\t1\t.\nl\t9\t1\tlink\n@@df\n/dev/md0 1000 400 600 40% /volume1\n"
        )
        self.assertEqual([e["name"] for e in entries], ["rawdata", "link", "note.txt"])
        self.assertIsNone(entries[0]["size"])
        self.assertEqual(entries[2]["size"], 12)
        self.assertEqual(free, {"total_bytes": 1000 * 1024, "free_bytes": 600 * 1024})
        self.assertEqual(
            nas.parse_progress("    123,456,789  45%   12.34MB/s    0:00:10 (xfr#3, to-chk=5/20)"),
            {"bytes": 123456789, "percent": 45, "speed": "12.34MB/s"},
        )
        self.assertIsNone(nas.parse_progress("sending incremental file list"))

    def test_ssh_errors_say_what_to_do(self):
        settings = {"user": "umi", "host": "10.0.0.5", "port": 22}
        self.assertIn("ssh-copy-id -p 22 umi@10.0.0.5", nas.explain("umi@10.0.0.5: Permission denied (publickey).", settings))
        self.assertIn("主机密钥", nas.explain("Host key verification failed.", settings))
        self.assertIn("拒绝连接", nas.explain("connect to host 10.0.0.5 port 22: Connection refused", settings))

    def test_delete_needs_the_account(self):
        with tempfile.TemporaryDirectory() as tmp:
            link = nas.Nas(Path(tmp))
            link.save({"host": "10.0.0.5", "user": "umi", "root": "/volume1/umi"})
            if not shutil.which("ssh"):
                self.skipTest("needs ssh")
            with self.assertRaises(nas.NasError) as caught:
                link.delete(["rawdata/a"], "admin@10.0.0.5")
            self.assertIn("umi@10.0.0.5", str(caught.exception))

    def test_datasets_go_to_the_folder_of_their_format(self):
        value = {**nas.DEFAULTS}
        link = nas.Nas.__new__(nas.Nas)
        self.assertEqual(link.dataset_folder(value, "v3.0"), "LerobotV3")
        self.assertEqual(link.dataset_folder(value, "v2.1"), "LerobotV2.1")
        self.assertEqual(link.dataset_folder(value, "2.0"), "LerobotV2.1")

    def test_download_checks_names_before_touching_the_nas(self):
        if not shutil.which("ssh"):
            self.skipTest("needs ssh")
        with tempfile.TemporaryDirectory() as tmp:
            link = nas.Nas(Path(tmp))
            link.save({"host": "10.0.0.5", "user": "umi", "root": "/volume1/umi"})
            local = Path(tmp) / "local"
            (local / "taken").mkdir(parents=True)
            for paths, words in (([], "勾选"), (["RawData/bad name"], "重命名"), (["RawData/taken"], "本机已有"),
                                 (["../x"], "目标目录之内"), ([""], "整个目标目录")):
                with self.assertRaises(nas.NasError, msg=paths) as caught:
                    link.start_download("raw", paths, local, "session.json")
                self.assertIn(words, str(caught.exception))

    def test_keys_found_in_the_ssh_folder(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in ("id_ed25519", "id_ed25519.pub", "known_hosts", "config", "nas_key", "nas_key.pub", "notes"):
                (Path(tmp) / name).write_text("x")
            self.assertEqual(nas.private_keys(tmp), ["id_ed25519", "nas_key"])


class BeijingTimeTests(unittest.TestCase):
    def test_recording_stamp_is_beijing_time_whatever_the_host_zone(self):
        import os, time
        from insight_capture.aruco_capture.capture import beijing_stamp
        before = os.environ.get("TZ")
        try:
            for zone in ("UTC", "America/New_York"):
                os.environ["TZ"] = zone
                time.tzset()
                # 2026-11-04 11:04:48 UTC is 19:04:48 in Beijing.
                self.assertEqual(beijing_stamp(1793790288), "20261104_190448")
        finally:
            if before is None:
                os.environ.pop("TZ", None)
            else:
                os.environ["TZ"] = before
            time.tzset()


class RawDataTests(unittest.TestCase):
    def test_entries_and_detail(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "rec_1"
            folder.mkdir()
            (folder / "session.json").write_text(json.dumps({
                "started_unix_ns": 2, "duration_s": 61.0, "status": "stopped",
                "config": {"fps": 30, "rgb": [{"name": "rgb_left_up"}], "head": {"image_topic": "/base_insight9/x"}},
            }))
            (folder / "segments.json").write_text("[]")
            (folder / "capture.sqlite3").write_bytes(b"0" * 1000)
            (Path(tmp) / "_devices.json").write_text("{}")
            rows = rawdata.entries(tmp, {"rec_1": ["ds"]}, busy={"rec_1"})
            self.assertEqual(len(rows), 1)
            row = rows[0]
            self.assertEqual((row["name"], row["fps"], row["cameras"], row["exported_to"], row["busy"]),
                             ("rec_1", 30, 2, ["ds"], True))
            self.assertGreaterEqual(row["size"], 1000)
            detail = rawdata.detail(folder)
            self.assertEqual(detail["params"]["采样频率(Hz)"], 30)
            self.assertEqual(detail["params"]["腕部相机"], "rgb_left_up")
            self.assertEqual(detail["files"][0]["name"], "capture.sqlite3")


class ScanTests(unittest.TestCase):
    def test_finds_datasets_below_a_folder(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name, episodes in (("a", 3), ("group/b", 5), ("group/deep/x/c", 1), ("a/inner", 9)):
                meta = Path(tmp) / name / "meta"
                meta.mkdir(parents=True)
                (meta / "info.json").write_text(json.dumps({"codebase_version": "v3.0", "total_episodes": episodes}))
            (Path(tmp) / "plain").mkdir()
            found = lerobot_view.scan(tmp)
            self.assertEqual([d["name"] for d in found], ["a", "group/b", "group/deep/x/c"])
            self.assertEqual(found[1]["episodes"], 5)
            self.assertEqual([d["name"] for d in lerobot_view.scan(tmp, depth=1)], ["a"])
            self.assertEqual(lerobot_view.scan(Path(tmp) / "a")[0]["name"], "a")


class VideoTimestampTests(unittest.TestCase):
    """v3.0 episodes' video times are times inside their own video file."""
    KEY = "observation.images.head"

    def rows(self, starts):
        k = self.KEY
        return [
            {"episode_index": i, "length": 30, f"videos/{k}/chunk_index": 0, f"videos/{k}/file_index": f,
             f"videos/{k}/from_timestamp": a, f"videos/{k}/to_timestamp": a + 1.0}
            for i, (f, a) in enumerate(starts)
        ]

    def write(self, root, rows):
        import pyarrow as pa
        import pyarrow.parquet as pq
        folder = Path(root) / "meta/episodes/chunk-000"
        folder.mkdir(parents=True)
        pq.write_table(pa.Table.from_pylist(rows), folder / "file-000.parquet")

    def test_rebase_moves_times_that_ran_on_across_files(self):
        import pyarrow.parquet as pq
        from insight_capture.aruco_capture.dataset import rebase_video_timestamps
        with tempfile.TemporaryDirectory() as tmp:
            # file 0 holds episodes 0-1 (0..2 s), file 1 holds 2-3 but says 2..4 s.
            self.write(tmp, self.rows([(0, 0.0), (0, 1.0), (1, 2.0), (1, 3.0)]))
            self.assertEqual(rebase_video_timestamps(tmp), 1)
            rows = pq.read_table(Path(tmp) / "meta/episodes/chunk-000/file-000.parquet").to_pylist()
            starts = [r[f"videos/{self.KEY}/from_timestamp"] for r in rows]
            self.assertEqual(starts, [0.0, 1.0, 0.0, 1.0])
            self.assertEqual(rebase_video_timestamps(tmp), 0)  # already right: untouched

    def test_player_rebases_without_touching_the_dataset(self):
        from insight_capture.aruco_capture import lerobot_view
        info = {"fps": 30, "features": {self.KEY: {"dtype": "video"}}}
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "meta/episodes").mkdir(parents=True)
            shifted = lerobot_view._file_offsets(Path(tmp), info, self.rows([(0, 0.0), (0, 1.0), (1, 2.0), (1, 3.0)]))
            self.assertEqual(shifted, {(self.KEY, 0, 1): 2.0})
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "meta/episodes").mkdir(parents=True)
            right = lerobot_view._file_offsets(Path(tmp), info, self.rows([(0, 0.0), (0, 1.0), (1, 0.0), (1, 1.0)]))
            self.assertEqual(right, {})


class GripperMergeTests(unittest.TestCase):
    def test_stream_fills_the_replies_this_host_missed(self):
        import numpy as np
        from insight_capture.aruco_capture import teleop
        direct = {"width": np.array([0.01, 0.02, 0.05]), "width_ok": np.array([True, True, True]),
                  "width_t": np.array([1.00, 1.05, 1.60]), "measured": np.ones(3, bool)}
        # The teleop program saw the 1.05 reply too (5 ms off), and two this host missed.
        stream = {"width": np.array([0.02, 0.03, 0.04, 0.09]), "width_ok": np.array([True, True, True, True]),
                  "width_t": np.array([1.055, 1.25, 1.40, 1.45]), "measured": np.array([True, True, True, False])}
        merged, added = teleop.merge_gripper(direct, stream)
        self.assertEqual(added, 2)
        self.assertEqual(merged["width_t"].tolist(), [1.00, 1.05, 1.25, 1.40, 1.60])
        self.assertEqual(merged["width"].tolist(), [0.01, 0.02, 0.03, 0.04, 0.05])


class DataApiTests(unittest.TestCase):
    def test_folders_rawdata_and_progress(self):
        root = Path(tempfile.mkdtemp())
        library = Path(tempfile.mkdtemp())
        (library / "set1" / "meta").mkdir(parents=True)
        (library / "set1" / "meta" / "info.json").write_text(json.dumps({"codebase_version": "v2.1", "total_episodes": 2}))
        capture = SimpleNamespace(
            root=root / "aruco-capture", active=None, draining=False, reconfiguring=False,
            record_mode="integrated", record_board="", config_path=Path("config/devices/x86-aruco/capture.json"),
            stop=lambda: None, close=lambda: None,
        )
        capture.root.mkdir()

        async def run():
            async with TestClient(TestServer(create_app(capture, ""))) as client:
                added = await (await client.post("/api/lerobot/folders", json={"path": str(library)})).json()
                again = await (await client.get("/api/lerobot/folders")).json()
                bad = await client.post("/api/lerobot/folders", json={"path": str(library / "missing")})
                removed = await (await client.delete("/api/lerobot/folders", json={"path": str(library)})).json()
                raw = await (await client.get("/api/rawdata")).json()
                progress = await (await client.get("/api/export/progress")).json()
                settings = await (await client.get("/api/nas/settings")).json()
                await client.post("/api/nas/settings", json={"user": ""})
                unconfigured = await client.get("/api/nas/list")
                return added, again, bad.status, removed, raw, progress, settings, unconfigured.status, await unconfigured.json()

        added, again, bad, removed, raw, progress, settings, status, body = asyncio.run(run())
        self.assertEqual(added, again)
        self.assertEqual(added[0]["datasets"][0]["name"], "set1")
        self.assertEqual(added[0]["datasets"][0]["path"], str((library / "set1").resolve()))
        self.assertEqual(bad, 400)
        self.assertEqual(removed, [])
        self.assertEqual(raw["entries"], [])
        self.assertIn("free_bytes", raw["disk"])
        self.assertEqual(progress, {"running": False})
        self.assertTrue(settings["configured"])
        self.assertEqual(settings["account"], "hzDataCollect@192.168.0.2")
        self.assertEqual(status, 400)
        self.assertIn("NAS 连接", body["error"])

        shutil.rmtree(root, ignore_errors=True)
        shutil.rmtree(library, ignore_errors=True)

    def test_rename_recording_and_dataset(self):
        root = Path(tempfile.mkdtemp())
        capture = SimpleNamespace(
            root=root / "aruco-capture", active=None, draining=False, reconfiguring=False,
            record_mode="integrated", record_board="", config_path=Path("config/devices/x86-aruco/capture.json"),
            stop=lambda: None, close=lambda: None,
        )
        for name in ("rec_a", "rec_b"):
            (capture.root / name).mkdir(parents=True)
            (capture.root / name / "session.json").write_text("{}")
        (root / "lerobot_datasets" / "ds_a" / "meta").mkdir(parents=True)

        async def run():
            async with TestClient(TestServer(create_app(capture, ""))) as client:
                out = []
                for url, name in (("/api/sessions/rec_a/rename", "rec_c"), ("/api/sessions/rec_b/rename", "rec_c"),
                                  ("/api/sessions/rec_b/rename", "bad name"), ("/api/datasets/ds_a/rename", "ds_b")):
                    response = await client.post(url, json={"name": name})
                    out.append((response.status, await response.json()))
                return out

        out = asyncio.run(run())
        self.assertEqual(out[0], (200, {"renamed": "rec_a", "name": "rec_c"}))
        self.assertTrue((capture.root / "rec_c" / "session.json").is_file())
        self.assertEqual(out[1][0], 400)
        self.assertIn("同名", out[1][1]["error"])
        self.assertEqual(out[2][0], 400)
        self.assertEqual(out[3][0], 200)
        self.assertTrue((root / "lerobot_datasets" / "ds_b").is_dir())
        shutil.rmtree(root, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
