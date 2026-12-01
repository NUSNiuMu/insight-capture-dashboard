#!/usr/bin/env python3
"""抓板子调试串口的开机日志，看板子开机卡在哪一步（启动固件、找不到 TF 卡、内核没起来……）。
把板子的调试串口用 USB 线接到笔记本，运行后给板子断电，等 3 秒再上电。

  sudo python3 deploy/rdk_x5/serial_log.py                  # 自动找 /dev/ttyUSB* 或 /dev/ttyACM*，115200，抓 90 秒
  sudo python3 deploy/rdk_x5/serial_log.py /dev/ttyUSB0 120
日志同时存到当前目录的 rdk_boot_log.txt。
"""
import glob
import os
import select
import subprocess
import sys
import termios
import time

BAUD = termios.B115200


def open_serial(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag: raw
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # 8N1, no flow control
    attrs[3] = 0  # lflag: no echo, no line editing
    attrs[4] = attrs[5] = BAUD
    attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def main():
    args = [a for a in sys.argv[1:] if not a.isdigit()]
    seconds = next((int(a) for a in sys.argv[1:] if a.isdigit()), 90)
    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    path = args[0] if args else (ports[0] if ports else "")
    if not path:
        print("没找到串口设备（/dev/ttyUSB* /dev/ttyACM*）：USB 线插的是不是板子的调试串口？最近的内核消息：")
        out = subprocess.run(["dmesg"], capture_output=True, text=True).stdout.splitlines()
        print("\n".join(line for line in out[-200:] if any(k in line for k in ("tty", "ch34", "cp210", "ftdi", "pl2303", "usb ")))[-3000:])
        sys.exit(1)
    if len(ports) > 1 and not args:
        print(f"有好几个串口：{', '.join(ports)}，先用 {path}（不对就在命令后面写上别的）")
    try:
        fd = open_serial(path)
    except OSError as exc:
        sys.exit(f"打不开 {path}：{exc.strerror}（要 sudo，或者被别的程序占着）")
    print(f"== 在 {path} 上抓 {seconds} 秒（115200）：现在给板子断电，等 3 秒再上电 ==", flush=True)
    received, start, next_note = 0, time.monotonic(), 15
    with open("rdk_boot_log.txt", "wb") as log:
        while (elapsed := time.monotonic() - start) < seconds:
            if select.select([fd], [], [], 0.5)[0]:
                try:
                    chunk = os.read(fd, 4096)
                except BlockingIOError:
                    chunk = b""
                if chunk:
                    received += len(chunk)
                    log.write(chunk)
                    log.flush()
                    sys.stdout.write(chunk.decode("utf-8", errors="replace"))
                    sys.stdout.flush()
            if elapsed >= next_note:
                if not received:
                    print(f"  {int(elapsed)} 秒，串口还没有任何输出", flush=True)
                next_note += 15
    os.close(fd)
    print(f"\n== 共收到 {received} 字节，存在 {os.path.abspath('rdk_boot_log.txt')} ==")
    if not received:
        print("串口一个字都没有：接的不是调试串口，或者板子连最早的启动固件都没跑起来")


if __name__ == "__main__":
    main()
