"""Robot state read straight from the TJ Marvin controller, without sending
anything to it.

The controller streams its state every millisecond as UDP to the address of
the last client that linked to it, on the vendor SDK's fixed port 4730
(contrlSDK/Robot.cpp: ``_local.sin_port = htons(4730)``); it keeps doing so
when no client runs. On 229 that is this machine: an AF_PACKET socket on the
robot-side NIC sees a copy of every datagram, whether or not
TJ_teleoperation_pico (which owns port 4730 while it runs) is there to take
them. Nothing is sent, nothing is bound on 4730, the teleop program is not
disturbed. Needs root or CAP_NET_RAW (the capture container has both).

Two datagram kinds (CRobot::DoRecv):

* ``"FX"`` + DCSS (1428 bytes): per arm (A = left, B = right) the output
  frame serial, measured joints (deg), joint command (deg), state and error
  codes. ~1 kHz.
* ``"CH"`` + DDSS (272 bytes): bytes relayed from an arm's 485 passthrough
  (m_CH 1 = A, 2 = B; m_SUB_CH 1 = the CAN terminal the gripper is on). A
  gripper reply is a 4-byte little-endian CAN id + the Damiao MIT feedback
  frame (TJ_teleoperation_pico tj_marvin/gripper_can.py). The motor only
  answers frames sent to it, so these arrive while the teleop program drives
  the gripper.

The one exception to listening only: while no teleop program runs, the
grippers are asked for their state (:class:`GripperQuery`), so the page shows
their opening. The ask is Damiao's status query (CAN id 0x7FF, motor id,
0xCC): the motor answers without moving and without being enabled. It is sent
exactly as the SDK sends 485 data (OnSetChDataA/B: "CH" + DDSS to the
controller's port 4729) and stops at once when a teleop program appears, so
it never mixes with the teleop program's own gripper frames (whose
confirmations would take any reply for theirs).

The fingertip pose comes from the measured joints through the same modified-DH
forward kinematics TJ_teleoperation_pico uses for its state stream
(tj_marvin.kinematics.DhTipFk), with the DH table of ccs_m6_40.MvKDCfg, the
168 mm fingertip and each arm base's place in the common frame W.
"""

import fcntl
import socket
import struct
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

SIDES = ("left", "right")
JOINTS = 7

# Modified DH rows (alpha_{i-1} deg, a_{i-1} mm, d_i mm, theta offset deg): 7
# joints + flange, the same for both arms. Read 2026-12-01 from
# TJ_teleoperation_pico configs/robot.json kine_config ccs_m6_40.MvKDCfg
# through tj_marvin.MarvinKinematics (offline, no robot).
DH = [
    [0.0, 0.0, 174.5, 0.0],
    [90.0, 0.0, 0.0, 0.0],
    [-90.0, 0.0, 287.0, 0.0],
    [90.0, 18.0, 0.0, 180.0],
    [90.0, 18.0, 314.0, 180.0],
    [90.0, 0.0, 0.0, 90.0],
    [90.0, 0.0, 0.0, 90.0],
    [90.0, 0.0, 95.0, 90.0],
]

DEFAULTS = {
    "enabled": True,
    "robot_ip": "192.168.1.190",
    "sdk_port": 4730,
    # null: the NIC whose address routes to robot_ip (found without sending).
    "interface": None,
    # Stored while recording; the controller sends ~1 kHz.
    "record_hz": 250.0,
    # Older than this, the direct state does not count as live.
    "stream_timeout_s": 0.2,
    "gripper_timeout_s": 0.3,
    # 485 channel per arm and the CAN ids a gripper answers with (slave, master).
    "grippers": {
        "left": {"channel": 1, "sub_channel": 1, "slave_id": 1, "can_ids": [1, 17], "motor": "DM4310"},
        "right": {"channel": 2, "sub_channel": 1, "slave_id": 2, "can_ids": [2, 18], "motor": "DM4310"},
    },
    # Gripper status queries while no teleop program runs on this machine.
    "query": {
        "enabled": True,
        "rate_hz": 20.0,
        "command_port": 4729,
        # A socket bound on any of these means a teleop / SDK client is here:
        # 4730 (the SDK's receive port), 63901 (TJ_teleoperation_pico's PICO port).
        "teleop_ports": [4730, 63901],
        # Another program's datagrams to the controller this recently: stay quiet.
        "quiet_s": 3.0,
    },
    "dh": DH,
    # Flange -> fingertip (robot.json tip_kine_params: 168 mm along z).
    "tip_mm": [0.0, 0.0, 168.0],
    # T_W_base (mm): W = X right, Y forward, Z up, origin midway between the
    # bases (robot.json base_spacing_mm 93); rotation = teleop.json
    # rotation_base_from_operator transposed (state_stream.base_poses_w).
    "base_W_mm": {
        "left": [[0.0, 0.0, -1.0, -46.5], [-1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        "right": [[0.0, 0.0, 1.0, 46.5], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
    },
    "source": "TJ_teleoperation_pico configs/robot.json (ccs_m6_40.MvKDCfg DH, tip 168 mm, base spacing 93 mm) "
              "and configs/teleop.json rotation_base_from_operator, read 2026-12-01",
}

# Damiao MIT feedback ranges (Q_MAX rad, DQ_MAX rad/s, TAU_MAX Nm), tj_marvin/gripper_can.py.
MOTOR_LIMITS = {"DM4310": (12.5, 30.0, 10.0), "DM4310_48V": (12.5, 50.0, 10.0)}

# DCSS layout (contrlSDK/FxRtCSDef.h): StateCtr[2] (3 int32 each), RT_IN[2]
# (368 bytes each), RT_OUT[2] (312 bytes each), parameter block.
DCSS_SIZE = 1428
_STATE = 0
_OUT = 24 + 2 * 368
_OUT_SIZE = 312
_OUT_POS = 4            # m_FB_Joint_Pos, after m_OutFrameSerial
_OUT_CMD = 4 + 3 * 28   # m_FB_Joint_Cmd, after Pos, Vel, PosE
DDSS_SIZE = 16 + 256

SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
SIOCGIFADDR = 0x8915
ETH_P_ALL = 0x0003


def settings(given):
    """The teleop.marvin section of capture.json over the defaults."""
    given = dict(given or {})
    merged = {**DEFAULTS, **given}
    merged["grippers"] = {side: {**DEFAULTS["grippers"][side], **((given.get("grippers") or {}).get(side) or {})}
                          for side in SIDES}
    merged["base_W_mm"] = {**DEFAULTS["base_W_mm"], **(given.get("base_W_mm") or {})}
    merged["query"] = {**DEFAULTS["query"], **(given.get("query") or {})}
    return merged


# -- datagrams ----------------------------------------------------------------
def parse_state(payload):
    """An ``FX`` datagram as {"serial", "joints", "cmd", "state"}, or None."""
    if len(payload) != 2 + DCSS_SIZE or payload[:2] != b"FX":
        return None
    body = memoryview(payload)[2:]
    serial, joints, command, state = [], [], [], []
    for k in range(2):
        base = _OUT + k * _OUT_SIZE
        serial.append(struct.unpack_from("<i", body, base)[0])
        joints.append(list(struct.unpack_from("<7f", body, base + _OUT_POS)))
        command.append(list(struct.unpack_from("<7f", body, base + _OUT_CMD)))
        state.append(list(struct.unpack_from("<3i", body, _STATE + 12 * k)))
    return {"serial": serial, "joints": joints, "cmd": command, "state": state}


def parse_channel(payload):
    """A ``CH`` datagram as {"channel", "sub_channel", "serial", "data"}, or None."""
    if len(payload) != 2 + DDSS_SIZE or payload[:2] != b"CH":
        return None
    channel, sub, serial, size = struct.unpack_from("<4i", payload, 2)
    if not 0 <= size <= 256:
        return None
    return {"channel": channel, "sub_channel": sub, "serial": serial, "data": bytes(payload[18:18 + size])}


def _uint_to_float(value, low, high, bits):
    return value / ((1 << bits) - 1) * (high - low) + low


def decode_mit(data, motor="DM4310"):
    """Damiao MIT feedback frame (8 bytes) -> {"q_rad", "dq", "tau", "err", "temp"}."""
    if len(data) != 8:
        return None
    q_max, dq_max, tau_max = MOTOR_LIMITS.get(motor, MOTOR_LIMITS["DM4310"])
    return {
        "q_rad": _uint_to_float((data[1] << 8) | data[2], -q_max, q_max, 16),
        "dq": _uint_to_float((data[3] << 4) | (data[4] >> 4), -dq_max, dq_max, 12),
        "tau": _uint_to_float(((data[4] & 0xF) << 8) | data[5], -tau_max, tau_max, 12),
        "err": (data[0] & 0xF0) >> 4,
        "temp": [data[6], data[7]],
    }


def gripper_reply(channel, config):
    """(side, feedback) when a 485 relay frame is a gripper's answer, else None."""
    for side in SIDES:
        g = config["grippers"][side]
        if channel["channel"] != g["channel"] or channel["sub_channel"] != g["sub_channel"]:
            continue
        data = channel["data"]
        if len(data) < 12:
            return None
        if int.from_bytes(data[:4], "little") not in g["can_ids"]:
            return None
        feedback = decode_mit(data[4:12], g["motor"])
        return (side, feedback) if feedback else None
    return None


STATUS_QUERY_CAN_ID = 0x7FF
STATUS_QUERY_CMD = 0xCC


def query_datagram(channel, motor_id, serial, sub_channel=1):
    """Damiao status query for one gripper, framed as the SDK's set_485_data:
    "CH" + DDSS {m_CH, m_SUB_CH, m_Serial, m_Size, m_Data[256]}, the data being
    the 4-byte little-endian CAN id 0x7FF + [id lo, id hi, 0xCC] padded to 8
    (tj_marvin gripper_can.build_485_payload / status_query_frame)."""
    data = STATUS_QUERY_CAN_ID.to_bytes(4, "little") + bytes([motor_id & 0xFF, (motor_id >> 8) & 0xFF,
                                                              STATUS_QUERY_CMD]).ljust(8, b"\0")
    return b"CH" + struct.pack("<4i", channel, sub_channel, serial, len(data)) + data.ljust(256, b"\0")


def ports_in_use(ports, tables=("/proc/net/udp", "/proc/net/udp6")):
    """Which of ``ports`` have a UDP socket bound on this machine (any address)."""
    wanted, found = set(int(p) for p in ports), set()
    for table in tables:
        try:
            lines = Path(table).read_text().splitlines()[1:]
        except OSError:
            continue
        for line in lines:
            fields = line.split()
            if len(fields) > 1 and ":" in fields[1]:
                port = int(fields[1].rsplit(":", 1)[1], 16)
                if port in wanted:
                    found.add(port)
    return sorted(found)


def sent_to(frame, robot_ip, port):
    """Source port of a UDP datagram from this machine to robot_ip:port, else None."""
    if len(frame) < 42 or frame[12:14] != b"\x08\x00":
        return None
    ip = frame[14:]
    ihl = (ip[0] & 15) * 4
    if ip[9] != 17 or ip[16:20] != robot_ip:
        return None
    source, destination = struct.unpack_from("!HH", ip, ihl)
    return source if destination == port else None


def udp_payload(frame, robot_ip, port):
    """The UDP payload of an Ethernet frame from robot_ip to ``port``, else None."""
    if len(frame) < 42 or frame[12:14] != b"\x08\x00":
        return None
    ip = frame[14:]
    ihl = (ip[0] & 15) * 4
    if ip[9] != 17 or ip[12:16] != robot_ip or struct.unpack_from("!H", ip, 6)[0] & 0x1FFF:
        return None
    if struct.unpack_from("!H", ip, ihl + 2)[0] != port:
        return None
    total = struct.unpack_from("!H", ip, 2)[0]
    return bytes(ip[ihl + 8:total])


# -- kinematics ---------------------------------------------------------------
def _mdh(alpha, a, d, theta):
    """Modified-DH link transforms for N angles: N x 4 x 4."""
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    out = np.zeros(theta.shape + (4, 4))
    out[:, 0, 0], out[:, 0, 1], out[:, 0, 3] = ct, -st, a
    out[:, 1, 0], out[:, 1, 1], out[:, 1, 2], out[:, 1, 3] = st * ca, ct * ca, -sa, -sa * d
    out[:, 2, 0], out[:, 2, 1], out[:, 2, 2], out[:, 2, 3] = st * sa, ct * sa, ca, ca * d
    out[:, 3, 3] = 1.0
    return out


def tip_poses(side, joints_deg, config):
    """Fingertip poses in W (N x 4 x 4, metres) from N x 7 joint angles (deg)."""
    q = np.radians(np.asarray(joints_deg, float).reshape(-1, JOINTS))
    pose = np.tile(np.eye(4), (len(q), 1, 1))
    for i, (alpha, a, d, offset) in enumerate(np.asarray(config["dh"], float)):
        theta = np.radians(offset) + (q[:, i] if i < JOINTS else 0.0)
        pose = pose @ _mdh(np.radians(alpha), a, d, np.broadcast_to(theta, (len(q),)))
    tip = np.eye(4)
    tip[:3, 3] = config["tip_mm"]
    pose = np.asarray(config["base_W_mm"][side], float) @ pose @ tip
    pose[:, :3, 3] /= 1000.0
    return pose


# -- passive reader -------------------------------------------------------------
def route_interface(robot_ip):
    """(interface name, local address) that reaches robot_ip. A connected UDP
    socket only asks the routing table: no packet leaves."""
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect((robot_ip, 4729))
        local = probe.getsockname()[0]
        for _, name in socket.if_nameindex():
            try:
                raw = fcntl.ioctl(probe.fileno(), SIOCGIFADDR, struct.pack("256s", name[:15].encode()))
            except OSError:
                continue
            if socket.inet_ntoa(raw[20:24]) == local:
                return name, local
    finally:
        probe.close()
    raise OSError(f"没有找到通往机械臂控制器 {robot_ip} 的网卡")


class Reader:
    """Listens to the controller's datagrams in a thread. ``on_state(t, ns,
    state)`` and ``on_gripper(t, ns, side, feedback)`` receive every decoded
    sample (t = host monotonic seconds of arrival, ns = kernel wall-clock
    stamp)."""

    def __init__(self, config, on_state=None, on_gripper=None):
        self.config = config
        self.on_state, self.on_gripper = on_state, on_gripper
        self.lock = threading.Lock()
        self.state = None
        self.received = 0.0
        self.gripper = {}           # side -> (t, feedback)
        self.arrivals = deque(maxlen=2000)
        self.gripper_arrivals = {side: deque(maxlen=200) for side in SIDES}
        self.last_serial = None
        self.missed = 0
        self.frames = 0
        self.interface = None
        self.error = None
        self.sock = None
        self.stop_event = threading.Event()
        self.thread = None
        self.own_ports = set()      # source ports of our own queries
        self.foreign_sent = 0.0     # last datagram another program sent the controller
        self.query = None

    def start(self):
        if not self.config.get("enabled", True):
            self.error = "已关闭（teleop.marvin.enabled）"
            return self
        try:
            name = self.config.get("interface")
            if not name:
                name, _ = route_interface(self.config["robot_ip"])
            sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETH_P_ALL))
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
            sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            sock.bind((name, 0))
            sock.settimeout(0.2)
        except PermissionError:
            self.error = "无权限监听机械臂网卡（需要 root 或 CAP_NET_RAW）"
            return self
        except OSError as exc:
            self.error = f"无法监听机械臂网卡：{exc}"
            return self
        self.sock, self.interface = sock, name
        self.thread = threading.Thread(target=self._run, name="marvin-rx", daemon=True)
        self.thread.start()
        return self

    def close(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(1)
        if self.sock is not None:
            self.sock.close()

    def _run(self):
        robot_ip = socket.inet_aton(self.config["robot_ip"])
        port = int(self.config["sdk_port"])
        command_port = int(self.config["query"]["command_port"])
        while not self.stop_event.is_set():
            try:
                frame, ancillary, _, _ = self.sock.recvmsg(2048, 64)
            except socket.timeout:
                continue
            except OSError:
                if self.stop_event.is_set():
                    return
                time.sleep(0.1)
                continue
            source = sent_to(frame, robot_ip, command_port)
            if source is not None:
                if source not in self.own_ports:
                    self.foreign_sent = time.monotonic()
                continue
            payload = udp_payload(frame, robot_ip, port)
            if payload is None:
                continue
            stamp_ns = None
            for level, kind, data in ancillary:
                if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(data) >= 16:
                    sec, nsec = struct.unpack_from("qq", data)
                    stamp_ns = sec * 1_000_000_000 + nsec
            self.ingest(payload, stamp_ns)

    def ingest(self, payload, stamp_ns=None, now=None):
        """One controller datagram (separate from the socket loop for tests).
        The kernel's receive stamp, moved onto the monotonic clock, is the
        sample time: it does not include this thread's scheduling delay."""
        wall, mono = time.time(), time.monotonic()
        if now is None:
            now = mono if stamp_ns is None else min(mono, mono - (wall - stamp_ns / 1e9))
        stamp_ns = int(wall * 1e9) if stamp_ns is None else int(stamp_ns)
        state = parse_state(payload)
        if state is not None:
            with self.lock:
                serial = state["serial"][0]
                if self.last_serial is not None:
                    step = (serial - self.last_serial) % 1_000_000
                    if 1 < step < 1000:
                        self.missed += step - 1
                self.last_serial = serial
                self.frames += 1
                self.state, self.received = state, now
                self.arrivals.append(now)
            if self.on_state:
                self.on_state(now, stamp_ns, state)
            return "state"
        channel = parse_channel(payload)
        if channel is not None:
            reply = gripper_reply(channel, self.config)
            if reply is not None:
                side, feedback = reply
                with self.lock:
                    self.gripper[side] = (now, feedback)
                    self.gripper_arrivals[side].append(now)
                if self.on_gripper:
                    self.on_gripper(now, stamp_ns, side, feedback)
                return "gripper"
        return None

    # -- live view --------------------------------------------------------------
    def fresh(self, within=None):
        within = self.config["stream_timeout_s"] if within is None else within
        return self.state is not None and time.monotonic() - self.received <= within

    def latest(self):
        with self.lock:
            return self.state, self.received

    def gripper_latest(self, side, within=None):
        within = self.config["gripper_timeout_s"] if within is None else within
        with self.lock:
            entry = self.gripper.get(side)
        if entry is None or time.monotonic() - entry[0] > within:
            return None
        return entry[1]

    @staticmethod
    def _rate(times, now, window=2.0):
        """Arrivals per second over the last ``window`` s (counted: bunched
        replies do not inflate it the way first-to-last spacing would)."""
        return round(sum(1 for t in times if now - t < window) / window, 1)

    def status(self):
        now = time.monotonic()
        with self.lock:
            state = self.state
            return {
                "listening": self.sock is not None,
                "interface": self.interface,
                "robot_ip": self.config["robot_ip"],
                "error": self.error,
                "connected": state is not None and now - self.received <= self.config["stream_timeout_s"],
                "age_s": None if state is None else round(now - self.received, 3),
                "rate_hz": self._rate(self.arrivals, now),
                "frames": self.frames,
                "missed": self.missed,
                "arm_state": state["state"] if state else None,
                "gripper_rate_hz": {side: self._rate(self.gripper_arrivals[side], now) for side in SIDES},
                "query": self.query.status() if self.query is not None else None,
            }


class GripperQuery:
    """Asks both grippers for their state at ``query.rate_hz`` while nothing
    else talks to the controller from here. Each round sends only when

    * the controller streams its state to this machine (otherwise its client
      is elsewhere, and a datagram from here could draw the stream away);
    * no socket is bound on the teleop ports (4730: the SDK client's own
      receive port, taken as it connects, before it touches a gripper);
    * no other program sent the controller anything for ``quiet_s``.

    Any of these failing stops it within one round."""

    def __init__(self, reader, ports=ports_in_use):
        self.reader = reader
        self.config = reader.config["query"]
        self.ports = ports
        self.sock = None
        self.serial = {side: 0 for side in SIDES}
        self.sent = deque(maxlen=200)
        self.blocked = "未启动"
        self.stop_event = threading.Event()
        self.thread = None
        reader.query = self

    def start(self):
        if not self.config.get("enabled", True):
            self.blocked = "已关闭（teleop.marvin.query.enabled）"
            return self
        if self.reader.sock is None:
            self.blocked = "没有在监听机械臂网卡"
            return self
        self.thread = threading.Thread(target=self._run, name="marvin-query", daemon=True)
        self.thread.start()
        return self

    def close(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(1)
        if self.sock is not None:
            self.sock.close()

    def reason(self, now=None):
        """Why no query may go out now, or None."""
        now = time.monotonic() if now is None else now
        if not self.reader.fresh():
            return "控制器没有向本机发送状态"
        busy = self.ports(self.config["teleop_ports"])
        if busy:
            return f"遥操作程序在运行（端口 {', '.join(map(str, busy))} 已被占用）"
        if now - self.reader.foreign_sent < float(self.config["quiet_s"]):
            return "其他程序正在向控制器发送数据"
        return None

    def round(self):
        """One round: both grippers asked, or the reason none was."""
        self.blocked = self.reason()
        if self.blocked is not None:
            return False
        if self.sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(("", 0))
            self.reader.own_ports.add(sock.getsockname()[1])
            self.sock = sock
        target = (self.reader.config["robot_ip"], int(self.config["command_port"]))
        for side in SIDES:
            g = self.reader.config["grippers"][side]
            self.serial[side] = self.serial[side] % 1_000_000 + 1
            self.sock.sendto(query_datagram(g["channel"], int(g["slave_id"]), self.serial[side],
                                            g["sub_channel"]), target)
        self.sent.append(time.monotonic())
        return True

    def _run(self):
        period = 1.0 / float(self.config["rate_hz"])
        while not self.stop_event.wait(period):
            try:
                self.round()
            except OSError as exc:
                self.blocked = f"发送失败：{exc}"

    def status(self):
        now = time.monotonic()
        return {
            "active": self.blocked is None and bool(self.sent) and now - self.sent[-1] < 1,
            "blocked": self.blocked,
            "rate_hz": Reader._rate(self.sent, now),
        }
