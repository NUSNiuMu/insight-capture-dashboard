#!/usr/bin/env python3
"""Control the RDK X5 recorder from the board itself (no capture host needed).

Talks to edge_agent.py (the insight-edge service) on 127.0.0.1:8767:
    python3 ~/insight_edge/edge_ctl.py status          readiness, recording, free space
    python3 ~/insight_edge/edge_ctl.py start [名字]    start a recording (default My_Capture)
    python3 ~/insight_edge/edge_ctl.py stop            stop it
    python3 ~/insight_edge/edge_ctl.py list            recordings on the board, copied or not
    python3 ~/insight_edge/edge_ctl.py prune           delete those already copied to a capture host
Standard library only.
"""

import argparse
import json
import socket
import sys
import time


def request(port, value, timeout=150):
    with socket.create_connection(("127.0.0.1", port), timeout=timeout) as sock:
        sock.sendall((json.dumps(value) + "\n").encode())
        reply = b""
        while not reply.endswith(b"\n"):
            chunk = sock.recv(65536)
            if not chunk:
                break
            reply += chunk
    return json.loads(reply)


def gb(value):
    return "未知" if value is None else "%.1f GB" % (value / 1e9)


def main():
    parser = argparse.ArgumentParser(description="RDK X5 录制控制（在板子上运行）")
    parser.add_argument("--port", type=int, default=8767)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status", help="状态")
    start = sub.add_parser("start", help="开始录制")
    start.add_argument("label", nargs="?", default="", help="录制名称（字母、数字、下划线、短横线）")
    sub.add_parser("stop", help="停止录制")
    sub.add_parser("list", help="板子上的录制")
    sub.add_parser("prune", help="删除已同步到笔记本的录制")
    args = parser.parse_args()
    body = {"cmd": args.cmd}
    if args.cmd == "start":
        body["label"] = args.label
    try:
        reply = request(args.port, body)
    except OSError as exc:
        print("连不上采集端（insight-edge 服务没在运行？）：%s" % exc)
        return 2
    if not reply.get("ok"):
        print("失败：" + reply.get("error", "未知错误"))
        return 1
    if args.cmd == "status":
        rate = reply.get("write_rate") or 0
        rate = rate if rate > 1e6 else 15e6  # no recent recording: about 15 MB/s
        free = reply.get("free_bytes")
        left = "" if free is None else "，约可再录 %d 分钟" % (free / rate / 60)
        print("板子 %s；剩余空间 %s%s；未同步录制 %d 条" % (reply["board"], gb(free), left, reply.get("unsynced", 0)))
        print("笔记本：" + (reply.get("host") or "未连接"))
        if reply.get("recording"):
            print("正在录制 %s：%.0f 秒，%.1f MB%s" % (
                reply["recording"], reply.get("elapsed_s", 0), reply.get("bytes", 0) / 1e6,
                "，问题：" + reply["error"] if reply.get("error") else ""))
            if reply.get("drops"):
                print("丢弃：", reply["drops"])
        else:
            print("未录制；" + ("可以开始录制" if not reply.get("problem") else "还不能录：" + reply["problem"]))
        for key, value in (reply.get("states") or {}).items():
            print("  %s：%s %s" % (key, value["state"], value.get("message") or ""))
    elif args.cmd == "start":
        print("开始录制 " + reply["name"])
    elif args.cmd == "stop":
        print("已保存 " + reply["name"] if reply.get("name") else "当前没有在录制")
    elif args.cmd == "list":
        for s in reply["sessions"]:
            started = s.get("started_unix_ns")
            when = time.strftime("%m-%d %H:%M", time.localtime(started / 1e9)) if started else "?"
            print("%-40s %s %6.0f 秒 %8.1f MB  %s" % (
                s["name"], when, s.get("duration_s") or 0, s["bytes"] / 1e6,
                "录制中" if s["status"] == "recording" else ("已同步" if s["synced"] else "未同步")))
        if not reply["sessions"]:
            print("板子上没有录制")
    elif args.cmd == "prune":
        print("已删除 %d 条已同步的录制" % len(reply["removed"]) + ("：" + "、".join(reply["removed"]) if reply["removed"] else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
