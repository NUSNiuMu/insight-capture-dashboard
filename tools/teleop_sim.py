"""Stand-in for TJ_teleoperation_pico's state stream, for testing teleop capture
without the robot.

Sends the same UDP JSON state packets (v1) at --rate Hz: both arms' fingertips
trace slow circles in the frame W, the grippers open and close, and the
joints drift. Press Enter (or type y + Enter) to send a recording request,
as the left controller's Y button would; the capture system's answers are
printed. Ctrl+C to quit.

    python3 tools/teleop_sim.py --host 127.0.0.1 --port 63950
"""

import argparse
import json
import math
import socket
import sys
import threading
import time

import numpy as np


def tip(side, t):
    """A slowly circling fingertip pose in W (m), gripper pointing forward/down."""
    sign = -1 if side == "left" else 1
    pose = np.eye(4)
    pose[:3, 3] = [sign * 0.25 + 0.05 * math.cos(t), 0.45 + 0.05 * math.sin(t), 0.15 + 0.03 * math.sin(0.5 * t)]
    yaw = 0.2 * math.sin(0.3 * t)
    c, s = math.cos(yaw), math.sin(yaw)
    pose[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return pose


def packet(seq, t, request):
    arms = {}
    for k, side in enumerate(("left", "right")):
        q = 0.643 + 0.643 * math.sin(0.8 * t + k)          # 0 (open) .. 1.286 (closed)
        joints = [10 * math.sin(0.2 * t + j + k) for j in range(7)]
        arms[side] = {
            "joints_deg": joints,
            "cmd_joints_deg": [v + 0.1 for v in joints],
            "tip_W": tip(side, t).tolist(),
            "gripper": {"cmd_pct": 100 * (1 - q / 1.286), "q_rad": q, "torque_nm": 0.0, "feedback_age_s": 0.02},
        }
    return {
        "v": 1, "seq": seq, "t_ns": time.time_ns(), "frame_serial": seq,
        "stage": "RUNNING", "arms": arms, "record_request": request,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=63950)
    parser.add_argument("--rate", type=float, default=100.0)
    args = parser.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.001)
    target = (args.host, args.port)
    state = {"id": 0, "until": 0.0}
    lock = threading.Lock()

    def keyboard():
        for _ in sys.stdin:
            with lock:
                state["id"] += 1
                state["until"] = time.monotonic() + 1.0
            print(f"-> 录制请求 id={state['id']} (toggle)", flush=True)

    threading.Thread(target=keyboard, daemon=True).start()
    print(f"sending to {target} at {args.rate:g} Hz; Enter = Y 键（开始/结束录制）", flush=True)
    period, start, seq, last = 1 / args.rate, time.monotonic(), 0, None
    try:
        while True:
            now = time.monotonic()
            with lock:
                request = {"id": state["id"], "action": "toggle"} if now < state["until"] else None
            sock.sendto(json.dumps(packet(seq, now - start, request)).encode(), target)
            seq += 1
            try:
                reply = json.loads(sock.recv(65536))
                summary = (reply.get("ack"), reply.get("recording"), reply.get("session"), reply.get("error"))
                if reply.get("ack") is not None or summary[1:] != last:
                    print(f"<- ack={summary[0]} recording={summary[1]} session={summary[2]} error={summary[3]}", flush=True)
                last = summary[1:]
            except (socket.timeout, BlockingIOError, ConnectionRefusedError):
                pass
            time.sleep(max(0.0, start + seq * period - time.monotonic()))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
