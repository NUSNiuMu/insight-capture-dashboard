"""Insight9's IMU and CameraInfo topics for edge_agent.py, read in a process of
their own.

edge_agent.py runs ROS, the cameras, the encoders, the link to the capture
host and the recorder in one Python process, and only one of its threads runs
Python at a time (the GIL). Insight9 publishes its IMU at 400 Hz and three
CameraInfo topics at 20 Hz: 460 callbacks a second, each costing rclpy's
executor about a millisecond on the board's Cortex-A55, for a gravity
direction and intrinsics that hardly change. Measured on a board while it
recorded: the GIL was held 89% of the time, the ROS thread got VIO out ~0.5 s
late and dropped a third of it. Here they cost that process nothing:

    python3 ros_side.py --domain 0 --topic /c1/camera/imu=sensor_msgs/msg/Imu \\
        --topic /c1/camera/color/camera_info=sensor_msgs/msg/CameraInfo ...

prints JSON lines on stdout:

    {"type": "imu", "topic": ..., "frame_id": ..., "stamp_ns": ..., "n": 40,
     "n_rest": 38, "a": [x, y, z]}
        every 0.1 s: n samples arrived, n_rest of them at rest (|a| within
        1.5 m/s^2 of 1 g, as HeadState.on_imu takes them) and "a" their mean
        (null when none was);
    {"type": "info", "topic": ..., "info": {width, height, distortion_model,
     d, k, r, p, frame_id, stamp_ns}}
        when it changes, and otherwise once a second.

It ends when edge_agent.py stops reading (a broken pipe) or terminates it.
"""

import argparse
import importlib
import json
import math
import os
import sys
import time

FLUSH_S = 0.1
INFO_REPEAT_S = 1.0


def _msg_class(type_name):
    package, _, name = type_name.split("/")
    return getattr(importlib.import_module(package + ".msg"), name)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Insight9 的 IMU 和 CameraInfo（edge_agent.py 的子进程）")
    parser.add_argument("--domain", type=int, default=0)
    parser.add_argument("--topic", action="append", default=[], help="话题=类型，如 /c1/camera/imu=sensor_msgs/msg/Imu")
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions

    context = rclpy.Context()
    try:
        rclpy.init(context=context, domain_id=args.domain, signal_handler_options=SignalHandlerOptions.NO)
    except TypeError:  # an rclpy without domain_id
        os.environ["ROS_DOMAIN_ID"] = str(args.domain)
        rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("insight_edge_side", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    imu, infos = {}, {}  # topic -> running sums; topic -> {"info", "sent", "changed"}

    def on_imu(topic):
        state = imu[topic] = {"sum": [0.0, 0.0, 0.0], "rest": 0, "n": 0, "frame": "", "stamp": 0}

        def callback(msg):
            a = msg.linear_acceleration
            x, y, z = float(a.x), float(a.y), float(a.z)
            state["n"] += 1
            state["frame"] = msg.header.frame_id
            state["stamp"] = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            norm = math.sqrt(x * x + y * y + z * z)
            if math.isfinite(norm) and abs(norm - 9.81) <= 1.5:
                total = state["sum"]
                total[0] += x
                total[1] += y
                total[2] += z
                state["rest"] += 1

        return callback

    def on_info(topic):
        state = infos[topic] = {"info": None, "sent": 0.0, "changed": False}

        def callback(msg):
            info = {
                "width": msg.width,
                "height": msg.height,
                "distortion_model": msg.distortion_model,
                "d": [float(x) for x in msg.d],
                "k": [float(x) for x in msg.k],
                "r": [float(x) for x in msg.r],
                "p": [float(x) for x in msg.p],
                "frame_id": msg.header.frame_id,
            }
            old = state["info"]
            state["changed"] = state["changed"] or old is None or old != info
            state["info"] = info
            state["stamp"] = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

        return callback

    for item in args.topic:
        topic, _, type_name = item.partition("=")
        if type_name.endswith("/Imu"):
            node.create_subscription(_msg_class(type_name), topic, on_imu(topic), qos_profile_sensor_data)
        elif type_name.endswith("/CameraInfo"):
            node.create_subscription(_msg_class(type_name), topic, on_info(topic), qos_profile_sensor_data)

    out, flushed = sys.stdout, time.monotonic()
    try:
        while True:
            executor.spin_once(timeout_sec=FLUSH_S / 2)
            now = time.monotonic()
            if now - flushed < FLUSH_S:
                continue
            flushed, lines = now, []
            for topic, state in imu.items():
                if not state["n"]:
                    continue
                rest = state["rest"]
                mean = [x / rest for x in state["sum"]] if rest else None
                lines.append({"type": "imu", "topic": topic, "frame_id": state["frame"], "stamp_ns": state["stamp"],
                              "n": state["n"], "n_rest": rest, "a": mean})
                state.update(sum=[0.0, 0.0, 0.0], rest=0, n=0)
            for topic, state in infos.items():
                if state["info"] is None or not (state["changed"] or now - state["sent"] >= INFO_REPEAT_S):
                    continue
                lines.append({"type": "info", "topic": topic, "info": dict(state["info"], stamp_ns=state["stamp"])})
                state.update(sent=now, changed=False)
            if lines:
                out.write("".join(json.dumps(line, separators=(",", ":")) + "\n" for line in lines))
                out.flush()
    except (BrokenPipeError, KeyboardInterrupt):
        return 0
    finally:
        try:
            node.destroy_node()
            context.try_shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
