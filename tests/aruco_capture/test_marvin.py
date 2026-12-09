import json
import socket
import sqlite3
import struct
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

from insight_capture.aruco_capture import marvin, teleop
from insight_capture.aruco_capture.dataset import align

from .test_teleop import FakeCapture, openpi_intrinsic, write_session

CONFIG = marvin.settings({})


def state_payload(serial, left, right, cmd_offset=1.0, state=(1, -1, 0)):
    """An "FX" datagram laid out as the controller sends it (DCSS, FxRtCSDef.h)."""
    body = bytearray(marvin.DCSS_SIZE)
    for k, joints in enumerate((left, right)):
        struct.pack_into("<3i", body, 12 * k, *state)
        base = 24 + 2 * 368 + 312 * k
        struct.pack_into("<i", body, base, serial)
        struct.pack_into("<7f", body, base + 4, *joints)
        struct.pack_into("<7f", body, base + 4 + 3 * 28, *[j + cmd_offset for j in joints])
    return b"FX" + bytes(body)


def mit_feedback(q_rad, motor_id=0x11):
    """A Damiao MIT feedback frame for position q (velocity and torque 0)."""
    q = round((q_rad + 12.5) / 25.0 * 0xFFFF)
    dq = round(30.0 / 60.0 * 0xFFF)
    tau = round(10.0 / 20.0 * 0xFFF)
    return bytes([motor_id & 0x0F, q >> 8, q & 0xFF, dq >> 4, ((dq & 0xF) << 4) | (tau >> 8), tau & 0xFF, 30, 32])


def channel_payload(channel, can_id, data, sub_channel=1):
    """A "CH" datagram: 485 passthrough bytes (CAN id LE + 8 data bytes)."""
    relay = can_id.to_bytes(4, "little") + data
    return b"CH" + struct.pack("<4i", channel, sub_channel, 7, len(relay)) + relay.ljust(256, b"\0")


def ethernet_frame(payload, src="192.168.1.190", dport=4730, proto=17, dst="192.168.1.165"):
    udp = struct.pack("!HHHH", 46037, dport, 8 + len(payload), 0) + payload
    ip = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 0, 0x4000, 64, proto, 0,
                     socket.inet_aton(src), socket.inet_aton(dst))
    return b"\0" * 12 + b"\x08\x00" + ip + udp


# Fingertip poses from TJ_teleoperation_pico (MarvinKinematics.tip_fk_copy +
# state_stream.tip_pose_w_m, robot.json / teleop.json of 2026-12-01).
REFERENCE = [
    ("left", [-115.0, -30.1, -39.1, -101.9, 121.0, 0.9, -30.6]),
    ("right", [115.0, -30.1, 39.1, -101.9, -121.0, 0.9, 30.6]),
    ("left", [0.0] * 7),
]


class ParseTests(unittest.TestCase):
    def test_state_datagram(self):
        left, right = [-115, -30.1, -39.1, -101.9, 121, 0.9, -30.6], [115, -30.1, 39.1, -101.9, -121, 0.9, 30.6]
        state = marvin.parse_state(state_payload(42, left, right))
        self.assertEqual(state["serial"], [42, 42])
        np.testing.assert_allclose(state["joints"][0], left, atol=1e-4)
        np.testing.assert_allclose(state["cmd"][1], np.add(right, 1.0), atol=1e-4)
        self.assertEqual(state["state"][0], [1, -1, 0])
        self.assertIsNone(marvin.parse_state(b"XX" + bytes(marvin.DCSS_SIZE)))
        self.assertIsNone(marvin.parse_state(b"FX" + bytes(10)))

    def test_gripper_reply(self):
        reply = marvin.gripper_reply(marvin.parse_channel(channel_payload(2, 18, mit_feedback(1.0))), CONFIG)
        self.assertEqual(reply[0], "right")
        self.assertAlmostEqual(reply[1]["q_rad"], 1.0, places=3)
        self.assertAlmostEqual(reply[1]["tau"], 0.0, places=2)
        self.assertEqual(reply[1]["temp"], [30, 32])
        # Another device on the bus, the other terminal, or a short frame: not a gripper.
        self.assertIsNone(marvin.gripper_reply(marvin.parse_channel(channel_payload(2, 5, mit_feedback(1.0))), CONFIG))
        self.assertIsNone(marvin.gripper_reply(marvin.parse_channel(channel_payload(1, 17, mit_feedback(1.0), 2)), CONFIG))
        self.assertIsNone(marvin.parse_channel(b"CH" + bytes(20)))

    def test_only_controller_datagrams_to_the_sdk_port(self):
        payload = state_payload(1, [0] * 7, [0] * 7)
        robot = socket.inet_aton("192.168.1.190")
        self.assertEqual(marvin.udp_payload(ethernet_frame(payload), robot, 4730), payload)
        self.assertIsNone(marvin.udp_payload(ethernet_frame(payload, src="192.168.1.20"), robot, 4730))
        self.assertIsNone(marvin.udp_payload(ethernet_frame(payload, dport=4729), robot, 4730))
        self.assertIsNone(marvin.udp_payload(ethernet_frame(payload, proto=6), robot, 4730))


class KinematicsTests(unittest.TestCase):
    def test_matches_the_teleop_programs_fingertip(self):
        poses = [marvin.tip_poses(side, [q], CONFIG)[0] for side, q in REFERENCE]
        np.testing.assert_allclose(poses[1], [
            [0.114763, -0.99122, -0.065675, 0.283216], [-0.195081, -0.087312, 0.976893, 0.589134],
            [-0.97405, -0.099299, -0.203389, -0.275007], [0.0, 0.0, 0.0, 1.0]], atol=1e-6)
        # The arms mirror each other across x = 0.
        np.testing.assert_allclose(poses[1][:3, 3], poses[0][:3, 3] * [-1, 1, 1], atol=1e-9)
        for p in poses:
            np.testing.assert_allclose(p[:3, :3] @ p[:3, :3].T, np.eye(3), atol=1e-9)
        # Zero joints: the arm stretched straight out of its base, the fingertip
        # 46.5 + 174.5 + 287 + 314 + 95 + 168 mm out along -x of W.
        np.testing.assert_allclose(poses[2][:3, 3], [-1.085, 0.0, 0.0], atol=1e-6)

    def test_batches(self):
        q = np.array([q for _, q in REFERENCE[:1]] * 3)
        many = marvin.tip_poses("left", q, CONFIG)
        self.assertEqual(many.shape, (3, 4, 4))
        np.testing.assert_allclose(many[2], marvin.tip_poses("left", q[0], CONFIG)[0])


class ReaderTests(unittest.TestCase):
    def test_counts_missed_frames_and_keeps_the_latest(self):
        states, grippers = [], []
        reader = marvin.Reader(CONFIG, lambda *a: states.append(a), lambda *a: grippers.append(a))
        for serial in (10, 11, 14):
            self.assertEqual(reader.ingest(state_payload(serial, [1] * 7, [2] * 7)), "state")
        self.assertEqual(reader.missed, 2)
        self.assertTrue(reader.fresh())
        self.assertEqual(reader.latest()[0]["serial"][0], 14)
        self.assertEqual(reader.ingest(channel_payload(1, 17, mit_feedback(0.5))), "gripper")
        self.assertAlmostEqual(reader.gripper_latest("left")["q_rad"], 0.5, places=3)
        self.assertIsNone(reader.gripper_latest("right"))
        self.assertEqual((len(states), len(grippers)), (3, 1))
        self.assertTrue(reader.status()["connected"])

    def test_kernel_stamp_sets_the_sample_time(self):
        reader = marvin.Reader(CONFIG)
        stamp = time.time_ns() - 3_000_000      # received by the kernel 3 ms ago
        reader.ingest(state_payload(1, [0] * 7, [0] * 7), stamp)
        self.assertAlmostEqual(time.monotonic() - reader.received, 0.003, delta=0.002)

    def test_disabled(self):
        reader = marvin.Reader(marvin.settings({"enabled": False})).start()
        self.assertIsNotNone(reader.error)
        self.assertFalse(reader.fresh())


class LinkDirectTests(unittest.TestCase):
    def test_live_view_prefers_the_controller(self):
        link = teleop.Link(FakeCapture())
        left = REFERENCE[0][1]
        link.reader.ingest(state_payload(1, left, REFERENCE[1][1]))
        link.reader.ingest(channel_payload(1, 17, mit_feedback(0.0)))
        observation = link.observation()["gripper_left"]
        self.assertTrue(observation["valid"])
        tip = marvin.tip_poses("left", [left], CONFIG)[0]
        # In the head frame; no head VIO here, so the gimbal counts as level.
        level = teleop.head_from_W(link.config, 0.0)
        np.testing.assert_allclose(np.array(observation["matrix"])[:3, 3], (level @ tip)[:3, 3], atol=1e-9)
        grippers = link.grippers()
        self.assertAlmostEqual(grippers["left"]["width_m"], 0.092, places=3)
        self.assertTrue(grippers["left"]["direct"])
        self.assertFalse(grippers["right"]["valid"])
        self.assertEqual(link.source(), "direct")
        self.assertTrue(link.fresh())

    def test_recording_stores_decimated_state_and_every_reply(self):
        capture = FakeCapture()
        link = teleop.Link(capture)
        capture.active = "S"
        start = time.monotonic()
        for k in range(40):   # 40 frames 1 ms apart
            link._direct_state(start + k / 1000, k, {"serial": [k, k]})
        link._direct_gripper(start, 0, "left", {"q_rad": 0.1})
        names = [s[1] for s in capture.submitted]
        self.assertEqual(names.count("gripper"), 1)
        self.assertEqual(names.count("marvin"), 10)    # 250 Hz of 1 kHz
        capture.active = None
        link._direct_state(start + 1, 0, {"serial": [0, 0]})
        self.assertEqual(len(capture.submitted), 11)


class GripperQueryTests(unittest.TestCase):
    def test_datagram_is_the_sdks_485_frame(self):
        datagram = marvin.query_datagram(2, 2, 7)
        self.assertEqual(len(datagram), 2 + 16 + 256)
        self.assertEqual(datagram[:2], b"CH")
        self.assertEqual(struct.unpack_from("<4i", datagram, 2), (2, 1, 7, 12))
        # tj_marvin gripper_can: {0xFF, 0x07, 0x00, 0x00, id lo, id hi, 0xCC} padded to 12 bytes.
        self.assertEqual(datagram[18:30], bytes([0xFF, 0x07, 0, 0, 2, 0, 0xCC, 0, 0, 0, 0, 0]))
        self.assertEqual(datagram[30:], bytes(244))
        self.assertEqual(marvin.parse_channel(datagram)["data"][:4], (0x7FF).to_bytes(4, "little"))

    def test_bound_ports_from_the_udp_table(self):
        with tempfile.TemporaryDirectory() as tmp:
            table = Path(tmp) / "udp"
            table.write_text(
                "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"
                "   1: 00000000:127A 00000000:0000 07 00000000:00000000 00:00000000 00000000  1000        0 1\n"
                "   2: A501A8C0:EB49 00000000:0000 07 00000000:00000000 00:00000000 00000000     0        0 2\n"
            )
            self.assertEqual(marvin.ports_in_use([4730, 63901], [str(table)]), [4730])
            self.assertEqual(marvin.ports_in_use([63901], [str(table), str(Path(tmp) / "missing")]), [])

    def test_sees_datagrams_this_machine_sends_the_controller(self):
        robot = socket.inet_aton("192.168.1.190")
        out = ethernet_frame(b"CH", src="192.168.1.165", dport=4729, dst="192.168.1.190")
        self.assertEqual(marvin.sent_to(out, robot, 4729), 46037)
        self.assertIsNone(marvin.sent_to(out, robot, 4730))
        self.assertIsNone(marvin.sent_to(ethernet_frame(b"FX"), robot, 4729))   # from the controller

    def query(self, ports=()):
        server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        server.bind(("127.0.0.1", 0))
        server.settimeout(1)
        self.addCleanup(server.close)
        config = marvin.settings({"robot_ip": "127.0.0.1", "query": {"command_port": server.getsockname()[1]}})
        reader = marvin.Reader(config)
        query = marvin.GripperQuery(reader, ports=lambda wanted: [p for p in ports if p in wanted])
        self.addCleanup(query.close)
        return reader, query, server

    def test_asks_both_grippers_when_nothing_else_talks_to_the_controller(self):
        reader, query, server = self.query()
        self.assertFalse(query.round())                 # no state streamed to this machine yet
        self.assertIn("控制器", query.blocked)
        reader.ingest(state_payload(1, [0] * 7, [0] * 7))
        self.assertTrue(query.round())
        self.assertIsNone(query.blocked)
        got = sorted(marvin.parse_channel(server.recvfrom(4096)[0])["channel"] for _ in range(2))
        self.assertEqual(got, [1, 2])
        self.assertEqual(reader.own_ports, {query.sock.getsockname()[1]})

    def test_quiet_while_a_teleop_program_runs(self):
        reader, query, _ = self.query(ports=[4730])
        reader.ingest(state_payload(1, [0] * 7, [0] * 7))
        self.assertFalse(query.round())
        self.assertIn("4730", query.blocked)
        reader, query, _ = self.query()
        reader.ingest(state_payload(1, [0] * 7, [0] * 7))
        reader.foreign_sent = time.monotonic()            # someone else sent the controller a frame
        self.assertFalse(query.round())
        self.assertIn("其他程序", query.blocked)
        self.assertIsNone(query.sock)                     # nothing was ever sent

    def test_disabled(self):
        reader = marvin.Reader(marvin.settings({"query": {"enabled": False}}))
        query = marvin.GripperQuery(reader).start()
        self.assertIn("已关闭", query.blocked)
        self.assertIsNone(query.thread)


def add_direct_rows(path, seconds=2.0, rate=250, gripper_rate=30):
    """Controller rows: joint 1 of each arm turns 10 deg/s, the gripper closes."""
    db = sqlite3.connect(path / "capture.sqlite3")
    base = np.array(REFERENCE[0][1])
    for k in range(int(seconds * rate) + 3):
        t = k / rate
        left = base + [10 * t, 0, 0, 0, 0, 0, 0]
        right = left * [-1, 1, -1, 1, -1, 1, -1]
        state = {"serial": [k, k], "joints": [left.tolist(), right.tolist()],
                 "cmd": [(left + 1).tolist(), (right + 1).tolist()], "state": [[1, -1, 0], [1, -1, 0]]}
        db.execute("INSERT INTO samples VALUES('robot','marvin',?,?,?)", (t, k, json.dumps(state).encode()))
    for k in range(int(seconds * gripper_rate) + 2 if gripper_rate else 0):
        t = k / gripper_rate
        for side in ("left", "right"):
            db.execute("INSERT INTO samples VALUES('robot','gripper',?,?,?)",
                       (t, k, json.dumps({"side": side, "q_rad": 1.286 * t / seconds}).encode()))
    db.commit()
    db.close()


class DirectDatasetTests(unittest.TestCase):
    def test_export_uses_the_controller_rows(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp))
            add_direct_rows(path)
            extras = {}
            _, grid, state, _, good, report, _ = align(path, extras)
            self.assertEqual(report["teleop"]["robot_source"], "controller")
            self.assertGreater(report["teleop"]["robot_rate_hz"], 240)
            self.assertTrue(good[1:].all())
            for i in (3, 12):
                # Head frame i was received 4 ms after its grid time (write_session);
                # the controller rows carry their own receive times.
                left = np.array(REFERENCE[0][1]) + [10 * (grid[i] + 0.004), 0, 0, 0, 0, 0, 0]
                tip = marvin.tip_poses("left", [left], CONFIG)[0]
                # No head VIO in this session: the gimbal counts as level.
                level = teleop.head_from_W(teleop.settings({}), 0.0)
                np.testing.assert_allclose(state[i, 0:3], (level @ tip)[:3, 3], atol=1e-4)
                rotation = tip[:3, :3] @ openpi_intrinsic([90, -90, 0])
                np.testing.assert_allclose(state[i, 3:9], rotation[:2].reshape(-1), atol=1e-4)
                self.assertAlmostEqual(float(extras["joints"][i, 0]), left[0], places=2)
                self.assertAlmostEqual(float(extras["joints"][i, 7]), -left[0], places=2)
            self.assertAlmostEqual(float(state[0, 9]), 0.092, places=3)
            self.assertLess(float(state[-1, 9]), 0.01)
            self.assertEqual(report["teleop"]["stages"], {"RUNNING": report["teleop"]["stages"]["RUNNING"]})

    def test_stream_openings_when_no_gripper_replies(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp))
            add_direct_rows(path, gripper_rate=0)
            _, _, state, _, good, report, _ = align(path)
            self.assertEqual(report["teleop"]["robot_source"], "controller")
            self.assertTrue(good[1:].all())
            self.assertAlmostEqual(float(state[0, 9]), 0.092, places=3)   # from the stream rows


if __name__ == "__main__":
    unittest.main()
