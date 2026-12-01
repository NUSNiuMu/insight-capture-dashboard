#!/usr/bin/env python3
"""板子 ping 不通时，在笔记本上查断在哪一段：网线链路、笔记本这头的地址和路由、板子有没有发包、
发出来的是什么地址（固定 IP、别的 IP、在要 DHCP，还是一个包都没有）。不改任何配置。

在仓库根目录运行（抓包要 root）：
  sudo python3 deploy/rdk_x5/find_board.py              # 抓 90 秒；开始后给板子断电，等 3 秒再上电
  sudo python3 deploy/rdk_x5/find_board.py enp4s0 120   # 指定网口和秒数
"""
import ipaddress
import socket
import struct
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

BOARD = "192.168.127.10"
# Addresses asked for over ARP every 2 s: the board's, and the RDK X3 factory one.
PROBES = [BOARD, "192.168.1.10"]
NET = Path("/sys/class/net")
DHCP_TYPES = {1: "DISCOVER", 2: "OFFER", 3: "REQUEST", 5: "ACK", 6: "NAK", 8: "INFORM"}


def run(*cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        return ""


def read(path):
    try:
        return path.read_text().strip()
    except OSError:
        return ""


def wired():
    """Physical Ethernet ports (USB adapters included), not Wi-Fi, docker or veth."""
    return [
        p.name for p in sorted(NET.iterdir())
        if read(p / "type") == "1" and (p / "device").exists() and not (p / "wireless").exists()
    ]


def link(name):
    carrier = read(NET / name / "carrier")
    speed = read(NET / name / "speed")
    if carrier == "1":
        return f"链路已接通{f' {speed} Mb/s' if speed and speed != '-1' else ''}"
    return "没有链路（网线没插好 / 对面没上电或网口没起来）"


def ipv4(name):
    return [line.split()[3] for line in run("ip", "-o", "-4", "addr", "show", "dev", name).splitlines()]


def mac(value):
    return ":".join(f"{b:02x}" for b in value)


def arp_request(src_mac, src_ip, target):
    frame = (
        b"\xff" * 6 + src_mac + struct.pack("!H", 0x0806)
        + struct.pack("!HHBBH", 1, 0x0800, 6, 4, 1)
        + src_mac + socket.inet_aton(src_ip) + b"\x00" * 6 + socket.inet_aton(target)
    )
    return frame.ljust(60, b"\x00")


def dhcp(payload):
    """(message type, hostname) of a DHCP packet's options, or None."""
    if len(payload) < 240 or payload[236:240] != b"\x63\x82\x53\x63":
        return None
    kind = host = None
    i, options = 0, payload[240:]
    while i + 1 < len(options) and options[i] != 255:
        if options[i] == 0:
            i += 1
            continue
        code, size = options[i], options[i + 1]
        value = options[i + 2 : i + 2 + size]
        if code == 53 and value:
            kind = DHCP_TYPES.get(value[0], str(value[0]))
        elif code == 12:
            host = value.decode(errors="replace")
        i += 2 + size
    return kind, host


def parse(frame, device):
    etype, at = struct.unpack("!H", frame[12:14])[0], 14
    if etype == 0x8100 and len(frame) >= 18:  # VLAN tag
        etype, at = struct.unpack("!H", frame[16:18])[0], 18
    device["types"][hex(etype)] += 1
    if etype == 0x0806 and len(frame) >= at + 28:
        op = struct.unpack("!H", frame[at + 6 : at + 8])[0]
        sender, target = socket.inet_ntoa(frame[at + 14 : at + 18]), socket.inet_ntoa(frame[at + 24 : at + 28])
        if sender != "0.0.0.0":
            device["ipv4"].add(sender)
            if op == 2:
                device["arp_replies"].add(sender)
        elif op == 1:
            device["claims"].add(target)  # address probe: about to take `target`
    elif etype == 0x0800 and len(frame) >= at + 20:
        header = (frame[at] & 0x0F) * 4
        source = socket.inet_ntoa(frame[at + 12 : at + 16])
        if source != "0.0.0.0":
            device["ipv4"].add(source)
        if frame[at + 9] == 17 and len(frame) >= at + header + 8:
            ports = struct.unpack("!HH", frame[at + header : at + header + 4])
            if ports == (68, 67):
                found = dhcp(frame[at + header + 8 :])
                if found:
                    device["dhcp"][found[0]] += 1
                    if found[1]:
                        device["hostname"] = found[1]
    elif etype == 0x86DD and len(frame) >= at + 40:
        source = ipaddress.IPv6Address(frame[at + 8 : at + 24])
        if not source.is_unspecified:
            device["ipv6"].add(str(source))


def main():
    args = [a for a in sys.argv[1:] if not a.isdigit()]
    seconds = next((int(a) for a in sys.argv[1:] if a.isdigit()), 90)
    ports = wired()
    route = run("ip", "-o", "route", "get", BOARD)
    route_dev = route.split(" dev ")[1].split()[0] if " dev " in route else ""
    iface = args[0] if args else (
        route_dev if route_dev in ports
        else next((p for p in ports if read(NET / p / "carrier") == "1"), ports[0] if ports else "")
    )

    print("== 笔记本这头 ==")
    for p in ports:
        print(f"有线网口 {p}：{link(p)}；IPv4 {', '.join(ipv4(p)) or '无'}")
    if not ports:
        print("没找到有线网口：" + ", ".join(p.name for p in sorted(NET.iterdir())))
    if not iface or not (NET / iface).exists():
        sys.exit("没有可用的有线网口，在命令后面写上网口名再试")
    addresses = ipv4(iface)
    print(f"到 {BOARD} 的路由：{route or '无'}")
    if route_dev != iface:
        print(f"  ！不走 {iface}：笔记本这头的固定地址（rdk-x5 连接）没在这个网口上生效")
    elif not any(a.startswith("192.168.127.") for a in addresses):
        print(f"  ！{iface} 上没有 192.168.127.x 的地址")
    if run("which", "nmcli"):
        rows = [r for r in run("nmcli", "-t", "-f", "NAME,DEVICE,STATE", "connection", "show").splitlines() if r.startswith("rdk-x5:")]
        bound = run("nmcli", "-g", "connection.interface-name", "connection", "show", "rdk-x5")
        print(f"NetworkManager rdk-x5：{rows[0] if rows else '没有这个连接'}；绑定网口 {bound or '未绑定'}")
    print(f"邻居表 {BOARD}：{run('ip', 'neigh', 'show', BOARD) or '无记录'}")

    try:
        sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0003))
    except PermissionError:
        sys.exit("抓包要 root：sudo python3 " + " ".join(sys.argv))
    sock.bind((iface, 0))
    sock.settimeout(0.5)
    own = bytes.fromhex(read(NET / iface / "address").replace(":", ""))
    source_ip = next((a.split("/")[0] for a in addresses), "0.0.0.0")
    run("ip", "neigh", "flush", "to", BOARD)
    print(f"\n== 在 {iface} 上抓包 {seconds} 秒：现在给板子断电，等 3 秒再上电 ==")
    devices, start, next_probe, next_note = {}, time.monotonic(), 0.0, 15
    while (elapsed := time.monotonic() - start) < seconds:
        if elapsed >= next_probe:
            for target in PROBES:
                try:
                    sock.send(arp_request(own, source_ip, target))
                except OSError:
                    pass
            next_probe = elapsed + 2
        if elapsed >= next_note:
            print(f"  {int(elapsed)} 秒，收到 {len(devices)} 台设备的包", flush=True)
            next_note += 15
        try:
            frame, address = sock.recvfrom(65535)
        except socket.timeout:
            continue
        if address[2] == socket.PACKET_OUTGOING or frame[6:12] == own or len(frame) < 14:
            continue
        device = devices.setdefault(frame[6:12], {
            "first": elapsed, "count": 0, "types": Counter(), "ipv4": set(), "arp_replies": set(),
            "claims": set(), "ipv6": set(), "dhcp": Counter(), "hostname": None,
        })
        device["count"] += 1
        parse(frame, device)

    print("\n== 收到的设备 ==")
    if not devices:
        print(f"{seconds} 秒内没收到任何设备的包（{link(iface)}）")
    for address, d in sorted(devices.items(), key=lambda item: item[1]["first"]):
        print(f"{mac(address)}  第 {d['first']:.1f} 秒起，{d['count']} 个包")
        if d["ipv4"]:
            replies = f"（回了对 {', '.join(sorted(d['arp_replies']))} 的 ARP）" if d["arp_replies"] else ""
            print(f"   IPv4：{', '.join(sorted(d['ipv4']))}{replies}")
        if d["claims"]:
            print(f"   开机时声明要用的地址：{', '.join(sorted(d['claims']))}")
        if d["dhcp"]:
            host = f"，主机名 {d['hostname']}" if d["hostname"] else ""
            print(f"   在发 DHCP：{', '.join(f'{k} ×{n}' for k, n in d['dhcp'].items())}{host}")
        if d["ipv6"]:
            print(f"   IPv6：{', '.join(sorted(d['ipv6']))}")
        if not (d["ipv4"] or d["claims"] or d["dhcp"] or d["ipv6"]):
            print(f"   只有这些类型的包：{dict(d['types'])}")
    print(f"\n== 现在 ping {BOARD} ==")
    print(run("ping", "-c", "3", "-W", "1", "-I", iface, BOARD) or "ping 没有输出")


if __name__ == "__main__":
    main()
