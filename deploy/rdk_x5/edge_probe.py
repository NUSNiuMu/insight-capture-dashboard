#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
edge_probe.py -- 不开工作台，直接连板子上的 edge_agent（insight-edge 服务）检查整条数据链路。
只用 Python 标准库。

默认让板子把所有 USB 摄像头、USB 串口、以及 Insight9 所有图像 / 内参 / IMU / 位姿话题都推过来，然后统计：
  · 每一路的帧率、带宽、单帧大小、传输延迟（板子收到 → 笔记本收到；鱼眼从内核采集时刻算起）
  · 两台机器的时钟差（用心跳估计）
  · 板子的 CPU、温度、发送队列、丢帧；板子收到的帧数 vs 实际推过来的帧数
  · ROS 话题列表、TF 坐标系、串口最近几行、各设备状态变化
每一路的第一帧存到 --out 目录（鱼眼 / 彩色存 .jpg，红外存 .pgm），可以直接打开看。

板子同一时间只服务一台电脑：工作台连着板子时探针会被拒绝，先停工作台
（docker compose -f deploy/aruco/compose.yml stop）。探针退出时让板子停掉所有采集。

用法:
  python3 deploy/rdk_x5/edge_probe.py                         # 默认连 192.168.127.10:8765，跑 30 秒
  python3 deploy/rdk_x5/edge_probe.py --seconds 60 --fps 60   # 鱼眼相机设成 60 fps
"""

import argparse
import array
import json
import os
import re
import socket
import struct
import time
from collections import defaultdict, deque


def read_exact(sock, n):
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    while got < n:
        k = sock.recv_into(view[got:], n - got)
        if k == 0:
            raise ConnectionError("板子断开了连接")
        got += k
    return bytes(buf)


def read_message(sock):
    hlen, plen = struct.unpack("!II", read_exact(sock, 8))
    return json.loads(read_exact(sock, hlen)), (read_exact(sock, plen) if plen else b"")


def send_message(sock, header, payload=b""):
    head = json.dumps(header, ensure_ascii=False).encode()
    sock.sendall(struct.pack("!II", len(head), len(payload)) + head + payload)


def percentile(values, q):
    if not values:
        return float("nan")
    values = sorted(values)
    return values[min(len(values) - 1, int(q * (len(values) - 1) + 0.5))]


def save_sample(directory, key, header, payload):
    """每一路存第一帧：JPEG 原样存；ROS 原始图按编码存成 PGM / PPM。"""
    base = os.path.join(directory, re.sub(r"[^A-Za-z0-9_.-]+", "_", key).strip("_"))
    kind = header.get("type")
    if kind == "jpeg" or header.get("msg") == "CompressedImage":
        path = base + ".jpg"
        with open(path, "wb") as f:
            f.write(payload)
        return path
    if header.get("msg") != "Image":
        return None
    width, height, step = header["width"], header["height"], header["step"]
    encoding = header["encoding"].lower()
    rows = [payload[r * step:r * step + width * (2 if "16" in encoding else 3 if encoding in ("rgb8", "bgr8") else 1)]
            for r in range(height)]
    if encoding in ("mono8", "8uc1"):
        path, data, head = base + ".pgm", b"".join(rows), b"P5\n%d %d\n255\n" % (width, height)
    elif encoding in ("mono16", "16uc1"):
        data = b"".join(rows)
        if not header.get("is_bigendian"):              # PGM 16 位要求大端
            swapped = array.array("H", data)
            swapped.byteswap()
            data = swapped.tobytes()
        path, head = base + ".pgm", b"P5\n%d %d\n65535\n" % (width, height)
    elif encoding in ("rgb8", "bgr8"):
        data = b"".join(rows)
        if encoding == "bgr8":
            swapped = bytearray(data)
            swapped[0::3], swapped[2::3] = data[2::3], data[0::3]
            data = bytes(swapped)
        path, head = base + ".ppm", b"P6\n%d %d\n255\n" % (width, height)
    else:
        return None
    with open(path, "wb") as f:
        f.write(head + data)
    return path


class Probe:
    def __init__(self, args):
        self.args = args
        self.offsets = deque(maxlen=600)              # 心跳：笔记本收到时刻 - 板子发出时刻
        self.streams = defaultdict(lambda: {"n": 0, "bytes": 0, "first": None, "last": None,
                                            "pairs": deque(maxlen=3000), "info": ""})
        self.samples, self.serial_lines = {}, defaultdict(lambda: deque(maxlen=3))
        self.stats, self.graph, self.tf, self.config_ack = None, None, {}, None
        self.start = time.monotonic()

    def offset(self):
        return min(self.offsets) if self.offsets else None

    def on_message(self, header, payload, arrival):
        kind = header.get("type")
        if kind == "hb":
            self.offsets.append(arrival - header["t"])
            return
        if kind == "hello":
            print("已连接板子：%s（协议版本 %s）" % (header.get("host"), header.get("version")))
        elif kind == "busy":
            raise ConnectionError("板子正被 %s 使用：先停掉工作台再跑探针" % header.get("peer"))
        elif kind == "state":
            print("  [状态] %-28s %-12s %s" % (header["key"], header["state"], header.get("message") or ""))
        elif kind == "stats":
            self.stats = header
        elif kind == "graph":
            self.graph = header
        elif kind == "tf":
            self.tf[(header["target"], header["source"])] = header
        elif kind == "config_ack":
            self.config_ack = header
            for x in header.get("rgb", []):
                print("  板子采集鱼眼：%-22s %s" % (x.get("name"), x.get("device") or x.get("topic")))
            for i, x in enumerate(header.get("serial", [])):
                print("  板子采集串口 %d：%s" % (i, x.get("device")))
        elif kind in ("jpeg", "ros", "serial"):
            key = ("image/" + header["name"] if kind == "jpeg" else
                   "serial/%d" % header["index"] if kind == "serial" else "ros:" + header["topic"])
            s = self.streams[key]
            s["n"] += 1
            s["bytes"] += len(payload)
            s["first"] = s["first"] or arrival
            s["last"] = arrival
            s["pairs"].append((arrival, header["t"]))
            if kind == "ros":
                s["info"] = header.get("msg", "")
                if header.get("msg") == "Image":
                    s["info"] = "Image %dx%d %s" % (header["width"], header["height"], header["encoding"])
                elif header.get("msg") == "CameraInfo":
                    s["info"] = "CameraInfo %dx%d fx=%.1f" % (header["width"], header["height"], header["p"][0])
            if kind == "serial":
                self.serial_lines[key].append(payload.decode(errors="replace"))
            if key not in self.samples and kind != "serial":
                self.samples[key] = save_sample(self.args.out, key, header, payload) or "-"

    def report(self, final=False):
        offset = self.offset()
        elapsed = time.monotonic() - self.start
        print("\n==== %s  t=%.0fs ====" % ("最终结果" if final else "中间结果", elapsed))
        if offset is None:
            print("还没收到心跳")
            return
        jitter = percentile([o - offset for o in self.offsets], 0.95) * 1000
        print("时钟差（笔记本 - 板子）%.3f s，心跳延迟抖动 p95 %.2f ms" % (offset, jitter))
        print("%-52s %7s %8s %8s  %-22s %s" % ("数据流", "Hz", "MB/s", "KB/帧", "延迟 ms p50/p95/max", "说明"))
        total = 0.0
        for key in sorted(self.streams):
            s = self.streams[key]
            span = (s["last"] - s["first"]) if s["n"] > 1 else 0
            hz = (s["n"] - 1) / span if span > 0 else 0
            mbs = s["bytes"] / span / 1e6 if span > 0 else 0
            total += mbs
            lat = [(a - t - offset) * 1000 for a, t in s["pairs"]]
            print("%-52s %7.1f %8.2f %8.1f  %6.1f/%6.1f/%6.1f    %s" % (
                key[:52], hz, mbs, s["bytes"] / max(1, s["n"]) / 1024,
                percentile(lat, 0.5), percentile(lat, 0.95), max(lat) if lat else float("nan"), s["info"]))
        print("合计 %.1f MB/s（千兆网线实际上限约 110 MB/s）" % total)
        if self.stats:
            st = self.stats
            print("板子：CPU %s%%  负载 %s  温度 %s°C  发送队列 %.1f MB  丢帧 %s" % (
                st.get("cpu_percent"), " ".join("%.1f" % x for x in st.get("load", [])),
                st.get("temperature_c"), st.get("queue_mb", 0), st.get("dropped") or "无"))
            if final:
                print("板子收到 / 推出 / 笔记本收到（条数）：")
                for key in sorted(set(st.get("received", {})) | set(st.get("sent", {}))):
                    print("  %-52s %8s %8s %8s" % (key[:52], st.get("received", {}).get(key, [0])[0],
                                                   st.get("sent", {}).get(key, [0])[0],
                                                   self.streams[key]["n"] if key in self.streams else 0))
        if final:
            if self.graph:
                print("\nROS 话题（名称 / 类型 / 发布者数）：")
                for name, types, pubs in sorted(self.graph["topics"]):
                    print("  %-55s %-35s %d" % (name, ",".join(types), pubs))
                frames = re.findall(r"^(\S+):", self.graph.get("frames") or "", re.M)
                print("TF 坐标系：", ", ".join(frames) or "无")
            for (target, source), h in sorted(self.tf.items()):
                print("TF %s <- %s: t=%s q=%s" % (target, source,
                                                  [round(x, 4) for x in h["translation"]],
                                                  [round(x, 4) for x in h["rotation"]]))
            for key, lines in sorted(self.serial_lines.items()):
                print("%s 最近几行：" % key)
                for line in lines:
                    print("   ", line[:160])
            print("\n样图（每一路第一帧）：")
            for key, path in sorted(self.samples.items()):
                print("  %-52s %s" % (key[:52], path))


def main():
    parser = argparse.ArgumentParser(description="检查 板子 → 笔记本 的数据链路")
    parser.add_argument("--host", default="192.168.127.10")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--fps", type=float, default=30, help="鱼眼相机帧率（0 = 保持相机当前设置）")
    parser.add_argument("--domain", type=int, default=0, help="Insight9 的 ROS_DOMAIN_ID")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--out", default="probe_samples")
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)

    config = {"head": {"subscribe_all": True}, "rgb": "auto", "serial": "auto", "ros_domain_id": args.domain,
              "auto_rgb": {"width": args.width, "height": args.height, "fps": args.fps}}
    probe = Probe(args)
    sock = socket.create_connection((args.host, args.port), timeout=5)
    sock.settimeout(5)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
    send_message(sock, {"type": "config", "config": config})
    print("已下发配置：自动采集所有 USB 摄像头 / 串口 + Insight9 全部话题，%d 秒后结束" % args.seconds)
    next_report = time.monotonic() + 10
    last_ping = 0.0
    try:
        while time.monotonic() - probe.start < args.seconds:
            header, payload = read_message(sock)
            arrival = time.monotonic()
            probe.on_message(header, payload, arrival)
            if arrival - last_ping >= 1:   # 板子据此判断这台电脑还在用它
                last_ping = arrival
                send_message(sock, {"type": "ping", "t": arrival})
            if time.monotonic() >= next_report:
                probe.report()
                next_report += 10
    except KeyboardInterrupt:
        pass
    except (OSError, ConnectionError) as exc:
        print("连接中断：%s" % exc)
    finally:
        try:   # 让板子停掉所有采集（空配置），探针退出后不占用设备
            send_message(sock, {"type": "config", "config": {"head": {}, "rgb": [], "serial": []}})
        except OSError:
            pass
        sock.close()
    probe.report(final=True)


if __name__ == "__main__":
    main()
