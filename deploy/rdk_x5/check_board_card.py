#!/usr/bin/env python3
"""在板子上查录制为什么会坏（笔记本上报 database disk image is malformed）：
  · TF 卡：型号、容量，内核和文件系统有没有报过读写错误；
  · 板子上每条录制自己的数据库是否完好（和笔记本上那份对比，就知道是卡上就坏了还是拷贝时坏的）；
  · 采集程序停止录制、写入失败的日志；
  · 写入 / 读回测试：实际写速度（最慢的一段）、写进去的数据读回来是否一样。
只读检查和一个用完即删的测试文件，不改录制。录制进行中不做写入测试。

笔记本上、仓库根目录：
  scp deploy/rdk_x5/check_board_card.py sunrise@192.168.127.10:/tmp/ && ssh -t sunrise@192.168.127.10 sudo python3 /tmp/check_board_card.py
可选：
  --all       检查板子上全部录制（默认最新 3 条）
  --test-gb N 写入测试的大小（默认 2）
  --fill      另外把卡的剩余空间写满再全部读回核对：查扩容卡（实际容量比标的小），要几十分钟，
              期间不能录制；如果真是扩容卡，写满时可能把系统也写坏，要换卡重刷
"""
import argparse
import json
import os
import random
import re
import socket
import sqlite3
import struct
import subprocess
import sys
import time
from contextlib import closing
from pathlib import Path
from urllib.parse import quote

CHUNK = 4 << 20
SEGMENT = 64 << 20  # fsync and time the writes in pieces this big
TTY = sys.stdout.isatty()
findings = []  # (severity, text) for the summary


def run(*cmd):
    try:
        done = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=120)
        return done.stdout.strip()
    except (OSError, subprocess.SubprocessError) as exc:
        return f"（{cmd[0]} 运行失败：{exc}）"


def gb(n):
    return f"{n / 1e9:.1f} GB"


def status(text):
    if TTY:
        print("\r" + text + "\033[K", end="", flush=True)


def clear():
    if TTY:
        print("\r\033[K", end="", flush=True)


def note(severity, text):
    findings.append((severity, text))


def read(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return ""


# ---------------------------------------------------------------- the card
def card():
    print("== TF 卡 ==")
    source = run("findmnt", "-n", "-o", "SOURCE", "/")
    parents = run("lsblk", "-no", "PKNAME", source).split() if source.startswith("/dev/") else []
    disk = parents[0] if parents else source[5:] if source.startswith("/dev/") else ""
    print(f"  系统分区 {source}，所在的盘 {disk or '未知'}")
    if disk:
        size = int(read(f"/sys/block/{disk}/size") or 0) * 512
        device = Path("/sys/block") / disk / "device"
        info = {k: read(device / k) for k in ("name", "manfid", "oemid", "date", "serial", "type")}
        print(f"  容量 {gb(size)}；型号 {info['name'] or '?'}，厂商号 {info['manfid'] or '?'}，OEM {info['oemid'] or '?'}，"
              f"生产日期 {info['date'] or '?'}，序列号 {info['serial'] or '?'}")
    for line in run("df", "-h", "--output=source,size,used,avail,pcent,target", "/").splitlines()[1:]:
        print("  " + line)
    return source


def kernel_errors(source):
    print("\n== 内核和文件系统报的错 ==")
    pattern = re.compile(r"mmc\d.*(error|timeout|reset|fail)|I/O error|EXT4-fs (error|warning)|Buffer I/O|"
                         r"blk_update_request|critical medium|recovery complete|orphan", re.I)
    lines = [line for line in run("dmesg").splitlines() if pattern.search(line)]
    if lines:
        print(f"  这次开机以来内核日志里有 {len(lines)} 行相关消息，最后几行：")
        for line in lines[-15:]:
            print("    " + line[:160])
        if any(re.search(r"I/O error|EXT4-fs error|Buffer I/O|blk_update_request|critical medium", x, re.I) for x in lines):
            note(2, "内核报过 TF 卡的读写错误 / 文件系统错误")
        if any(re.search(r"recovery complete|orphan", x, re.I) for x in lines):
            note(1, "这次开机时文件系统做过恢复：上次没正常关机（断电？）")
    else:
        print("  这次开机以来内核日志里没有读写错误")
    if source.startswith("/dev/"):
        wanted = ("Filesystem state", "FS Error count", "First error time", "First error function",
                  "Last error time", "Last error function")
        rows = [line for line in run("dumpe2fs", "-h", source).splitlines() if line.startswith(wanted)]
        for line in rows:
            print("  " + re.sub(r"\s{2,}", " ", line))
        count = next((line.split(":", 1)[1].strip() for line in rows if line.startswith("FS Error count")), "0")
        if count not in ("", "0"):
            note(2, f"文件系统记录过 {count} 次错误（开机以来和以前的都算）")
        state = next((line.split(":", 1)[1].strip() for line in rows if line.startswith("Filesystem state")), "clean")
        if "error" in state:
            note(2, f"文件系统状态：{state}")


# ---------------------------------------------------------------- recordings on the board
def recording_root():
    unit = read("/etc/systemd/system/insight-edge.service")
    match = re.search(r"^WorkingDirectory=(.+)/insight_edge\s*$", unit, re.M)
    home = Path(match.group(1)) if match else Path("/home") / (os.environ.get("SUDO_USER") or "sunrise")
    return home / "aruco-capture"


def recordings(check_all):
    root = recording_root()
    print(f"\n== 板子上的录制（{root}）==")
    rows = []
    for meta_path in root.glob("*/session.json"):
        try:
            meta = json.loads(meta_path.read_text())
        except (OSError, ValueError):
            meta = {}
        rows.append((meta.get("started_unix_ns") or 0, meta_path.parent, meta))
    rows.sort(key=lambda r: (r[0], r[1].name), reverse=True)
    if not rows:
        print("  没有录制（同步后清理掉了？）")
        return root, []
    damaged, checked = [], []
    for k, (_, path, meta) in enumerate(rows):
        database = path / "capture.sqlite3"
        size = database.stat().st_size if database.is_file() else 0
        drops = sum((meta.get("queue_drops") or {}).values())
        flush = meta.get("stop_flush") or {}
        parts = [meta.get("status") or "?", "已同步" if (path / ".synced").exists() else "未同步",
                 f"{float(meta.get('duration_s') or 0) / 60:.1f} 分钟", gb(size)]
        if drops:
            parts.append(f"录制时丢了 {drops} 条")
        if flush:
            parts.append(f"停止时缓冲 {flush.get('buffered_mb')} MB、写完用了 {flush.get('seconds')} 秒")
        if Path(str(database) + "-journal").exists():
            parts.append("有没写完的事务（-journal）")
        verdict = ""
        journal = Path(str(database) + "-journal")
        if journal.exists() and journal.stat().st_size > 0:
            verdict = "数据库还有没写完的事务（-journal）：被标成停止时数据还没写完"
            note(1, f"{path.name} 停止后数据库还有没写完的事务：拷走的那份会是坏的（旧版采集端的问题）")
        elif check_all or k < 3:
            status(f"  检查 {path.name}（{gb(size)}）…")
            try:
                with closing(sqlite3.connect(f"file:{quote(str(database))}?mode=ro", uri=True)) as db:
                    result = [str(r[0]) for r in db.execute("PRAGMA quick_check(3)")]
                lines = [x for r in result for x in r.splitlines() if not x.startswith("***")]
                verdict = "数据库完好" if lines == ["ok"] else "数据库损坏：" + "；".join(lines)[:150]
            except sqlite3.Error as exc:
                verdict = f"数据库打不开：{exc}"
            clear()
            checked.append(path.name)
            if verdict != "数据库完好":
                damaged.append(path.name)
        print(f"  {path.name}：{'，'.join(parts)}" + (f"\n      {verdict}" if verdict else ""))
        if meta.get("error"):
            print(f"      录制时的错误：{str(meta['error'])[:150]}")
            if re.search(r"写入失败|保存失败|I/O error", str(meta["error"])):
                note(2, f"{path.name} 录制时写卡出错：{str(meta['error'])[:80]}")
        if drops > 100:
            note(1, f"{path.name} 录制时丢了 {drops} 条（卡写得比数据来得慢）")
    if damaged:
        note(2, "板子卡上的录制本身就坏了：" + "、".join(damaged))
    elif checked:
        note(0, "检查过的板子上的录制都完好：" + "、".join(checked))
    return root, [name for name in checked if name not in damaged]


def agent_log():
    print("\n== 采集程序日志（开始 / 停止录制、写入出错）==")
    pattern = re.compile(r"开始录制|停止录制|录制已保存|写入失败|保存失败|录制问题|异常中断|回滚|Traceback|Error")
    lines = [x for x in run("journalctl", "-u", "insight-edge", "--no-pager", "-n", "20000", "-o", "cat").splitlines()
             if pattern.search(x)]
    for line in lines[-25:]:
        print("  " + line[:170])
    if not lines:
        print("  （没有相关日志）")
    if any(("写入失败" in x or "保存失败" in x) for x in lines):
        note(2, "采集程序写数据库时报过错（见上面的日志）")


# ---------------------------------------------------------------- write / read test
def recording_now():
    try:
        with socket.create_connection(("127.0.0.1", 8767), timeout=5) as sock:
            sock.sendall(b'{"cmd": "status"}\n')
            reply = b""
            while not reply.endswith(b"\n"):
                chunk = sock.recv(65536)
                if not chunk:
                    break
                reply += chunk
        return json.loads(reply).get("recording")
    except (OSError, ValueError):
        return None


_base = {}


def block(seed, index):
    """Chunk `index` of the test data: random bytes (made once per seed), every 4 KB of it
    stamped with the seed and its own block number, so data read back from the wrong place
    (a card that wraps around past its real size) never matches. Cheap enough not to slow
    the card's measurement down on the board's CPU."""
    base = _base.get(seed)
    if base is None:
        base = _base[seed] = random.Random(seed).randbytes(CHUNK)
    data = bytearray(base)
    first = index * (CHUNK // 4096)
    for k in range(CHUNK // 4096):
        struct.pack_into("<QQ", data, k * 4096, seed, first + k)
    return bytes(data)


def drop_caches():
    os.sync()
    try:
        Path("/proc/sys/vm/drop_caches").write_text("3")
    except OSError:
        pass


def write_file(path, size, seed, label):
    """Write `size` bytes of seeded data; returns (MB/s overall, MB/s of the slowest 64 MB)."""
    start, slowest, done = time.monotonic(), None, 0
    with open(path, "wb") as f:
        while done < size:
            t = time.monotonic()
            piece = 0
            while piece < SEGMENT and done < size:
                f.write(block(seed, done // CHUNK))
                done += CHUNK
                piece += CHUNK
            f.flush()
            os.fsync(f.fileno())
            rate = piece / 1e6 / max(time.monotonic() - t, 1e-6)
            slowest = rate if slowest is None else min(slowest, rate)
            status(f"  {label}写入 {gb(done)} / {gb(size)}，{done / 1e6 / max(time.monotonic() - start, 1e-6):.0f} MB/s")
    clear()
    return done / 1e6 / max(time.monotonic() - start, 1e-6), slowest


def verify_file(path, size, seed, label):
    """Read it back; returns (MB/s, first bad offset or None)."""
    start, done = time.monotonic(), 0
    with open(path, "rb") as f:
        while done < size:
            if f.read(CHUNK) != block(seed, done // CHUNK):
                clear()
                return done / 1e6 / max(time.monotonic() - start, 1e-6), done
            done += CHUNK
            status(f"  {label}读回核对 {gb(done)} / {gb(size)}")
    clear()
    return done / 1e6 / max(time.monotonic() - start, 1e-6), None


def write_test(root, size_gb, fill):
    print(f"\n== 写入 / 读回测试（在 {root} 所在的分区）==")
    if recording_now():
        print("  正在录制，跳过（停止录制后再运行）")
        return
    folder = root / ".cardtest"
    folder.mkdir(parents=True, exist_ok=True)
    try:
        free = os.statvfs(root).f_bavail * os.statvfs(root).f_frsize
        size = min(int(size_gb * 1e9), free - (2 << 30)) // CHUNK * CHUNK
        if size < (256 << 20):
            print(f"  剩余空间只有 {gb(free)}，不做写入测试")
            return
        seed = int(time.time())
        path = folder / "test.bin"
        rate, slowest = write_file(path, size, seed, "")
        drop_caches()
        read_rate, bad = verify_file(path, size, seed, "")
        path.unlink()
        print(f"  写 {gb(size)}：平均 {rate:.0f} MB/s，最慢的一段（64 MB）{slowest:.1f} MB/s；读回 {read_rate:.0f} MB/s")
        if bad is not None:
            print(f"  ！读回来的数据和写进去的不一样（从第 {gb(bad)} 处开始）")
            note(2, "写进卡的数据读回来不一样：卡坏了或是扩容卡")
        elif not fill:
            print(f"  读回来的数据和写进去的一样（只写 {gb(size)} 查不出扩容卡：扩容卡写超了会覆盖别的数据，要查加 --fill）")
        else:
            print("  读回来的数据和写进去的一样")
        if rate < 15:
            note(1, f"卡平均只能写 {rate:.0f} MB/s，低于录制要的约 15 MB/s：录制会丢数据，停止时要等很久")
        elif slowest < 5:
            note(1, f"卡写入时有明显卡顿（最慢一段 {slowest:.1f} MB/s）")
        if fill:
            fill_test(folder, seed + 1, rate)
    finally:
        for leftover in folder.glob("*"):
            leftover.unlink()
        folder.rmdir()


def fill_test(folder, seed, rate):
    stat = os.statvfs(folder)
    free = stat.f_bavail * stat.f_frsize - (2 << 30)
    count = int(free // (1 << 30))
    if count < 1:
        print("  剩余空间不够做写满测试")
        return
    minutes = count * (1 << 30) / 1e6 / max(rate, 1) / 60
    print(f"\n  写满测试：写 {count} 个 1 GB 文件再读回，写入约 {minutes:.0f} 分钟，读回再加约 {minutes / 3:.0f} 分钟")
    for i in range(count):
        write_file(folder / f"fill_{i:04d}.bin", 1 << 30, seed + i, f"[{i + 1}/{count}] ")
    drop_caches()
    for i in range(count):
        _, bad = verify_file(folder / f"fill_{i:04d}.bin", 1 << 30, seed + i, f"[{i + 1}/{count}] ")
        if bad is not None:
            print(f"  ！第 {i + 1} 个文件（写到卡上约 {gb(i * (1 << 30))} 之后的数据）读回来不对：实际容量比标的小，或卡坏了")
            note(2, f"写满测试：写到约 {gb(i * (1 << 30))} 之后的数据读回来不对（扩容卡或坏卡）")
            return
    print(f"  写满 {count} GB 再读回，全部正确：卡的容量是真的")
    note(0, "写满测试通过：卡的容量是真的")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--all", action="store_true", help="检查板子上全部录制（默认最新 3 条）")
    parser.add_argument("--test-gb", type=float, default=2, help="写入测试的大小，GB")
    parser.add_argument("--fill", action="store_true", help="把剩余空间写满再读回核对（查扩容卡）")
    args = parser.parse_args()
    if os.geteuid() != 0:
        sys.exit("要 root：sudo python3 " + " ".join(sys.argv))
    source = card()
    kernel_errors(source)
    root, intact = recordings(args.all)
    agent_log()
    write_test(root, args.test_gb, args.fill)
    print("\n== 结论 ==")
    for level, text in sorted(findings, key=lambda f: -f[0]):
        print(f"  {'！' if level == 2 else '·'} {text}")
    if any(level == 2 for level, _ in findings):
        print("  → TF 卡有问题：换一张新卡（正规渠道的 A2 / V30，128 GB 以上），用 flash_tf_card.py 刷好再用")
    elif intact:
        print("  → 卡没查出问题，板子上的录制也是好的：笔记本上坏的那份是拷贝时坏的（板子数据还没写完就被标成了停止），"
              "更新采集端（deploy_edge.sh）后不会再出现")
    else:
        print("  → 卡没查出问题（板子上没有能对比的录制）：更新采集端（deploy_edge.sh）后再录一条看看")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\n中断了（aruco-capture/.cardtest 要是还在，直接删掉）")
