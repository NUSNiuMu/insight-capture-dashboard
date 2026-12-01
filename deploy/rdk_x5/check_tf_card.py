#!/usr/bin/env python3
"""用读卡器在笔记本上检查板子的 TF 卡：文件系统有没有损坏、卡里装的是什么系统、板子上的录制哪些还没拷到笔记本；
加 --copy-to 把没拷过的录制拷出来（拷到 outputs/aruco-capture 后页面里就能看到，和板子自己拷过来的一样）。

板子关机、拔下 TF 卡插进读卡器接到笔记本，在仓库根目录运行：
  sudo python3 deploy/rdk_x5/check_tf_card.py                                   # 只检查
  sudo python3 deploy/rdk_x5/check_tf_card.py --copy-to outputs/aruco-capture   # 检查，并拷出没拷过的录制
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path


def run(*cmd, timeout=600):
    try:
        done = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return done.returncode, (done.stdout + done.stderr).strip()
    except (OSError, subprocess.TimeoutExpired) as exc:
        return -1, str(exc)


def gb(n):
    return f"{n / 1e9:.1f} GB" if n >= 1e9 else f"{n / 1e6:.0f} MB"


def blockdevices():
    code, out = run("lsblk", "-J", "-b", "-o", "NAME,PATH,SIZE,TYPE,FSTYPE,LABEL,MOUNTPOINT,RM,HOTPLUG,TRAN,MODEL")
    if code:
        sys.exit("lsblk 失败：" + out)
    return json.loads(out)["blockdevices"]


def system_disks(disks):
    """Disks holding this laptop's own mounts (/, /boot, /home ...): never the card."""
    own = set()
    for disk in disks:
        for part in [disk] + disk.get("children", []):
            if part.get("mountpoint") in ("/", "/boot", "/boot/efi", "/home", "[SWAP]"):
                own.add(disk["name"])
    return own


def card_disks(disks):
    own = system_disks(disks)
    return [
        d for d in disks
        if d["type"] == "disk" and d["name"] not in own and d.get("size")
        and (d.get("rm") in (True, "1") or d.get("hotplug") in (True, "1") or d.get("tran") in ("usb", "mmc")
             or d["name"].startswith("mmcblk"))
    ]


def fsck(part):
    """Read-only check of an unmounted ext4 partition."""
    code, out = run("e2fsck", "-fn", part["path"])
    lines = [line for line in out.splitlines() if line.strip()]
    if code == 0:
        return "干净，没有错误"
    if code == -1:
        return "没能检查：" + out
    return f"有问题（e2fsck 退出码 {code}）：\n      " + "\n      ".join(lines[-12:])


def inspect_root(root):
    """What an RDK rootfs mounted at `root` holds: system, the edge agent's board.json, recordings."""
    info = {"system": None, "versions": {}, "kernels": [], "board": None, "recordings": []}
    os_release = root / "etc/os-release"
    if os_release.is_file():
        for line in os_release.read_text(errors="replace").splitlines():
            if line.startswith("PRETTY_NAME="):
                info["system"] = line.split("=", 1)[1].strip('"')
    for path in sorted((root / "etc").glob("*version*")):
        if path.is_file() and path.stat().st_size < 4096:
            text = path.read_text(errors="replace").strip().splitlines()
            if text:
                info["versions"][path.name] = text[0][:120]
    modules = root / "lib/modules"
    if modules.is_dir():
        info["kernels"] = sorted(p.name for p in modules.iterdir() if p.is_dir())
    for home in sorted((root / "home").glob("*")):
        board = home / "insight_edge/board.json"
        if board.is_file() and info["board"] is None:
            try:
                data = json.loads(board.read_text())
                config = data.get("capture_config") or {}
                info["board"] = {
                    "path": str(board.relative_to(root)),
                    "board_id": data.get("board_id"),
                    "updated": time.strftime("%Y-%m-%d %H:%M", time.localtime(data["updated_unix"])) if data.get("updated_unix") else "?",
                    "cameras": len(config.get("rgb", [])),
                }
            except (OSError, ValueError) as exc:
                info["board"] = {"path": str(board.relative_to(root)), "error": str(exc)}
        for meta_path in sorted((home / "aruco-capture").glob("*/session.json")):
            folder = meta_path.parent
            try:
                meta = json.loads(meta_path.read_text())
            except (OSError, ValueError):
                meta = {}
            size = sum(f.stat().st_size for f in folder.rglob("*") if f.is_file())
            info["recordings"].append({
                "folder": folder,
                "name": folder.name,
                "status": meta.get("status", "?"),
                "duration_s": meta.get("duration_s"),
                "bytes": size,
                "synced": (folder / ".synced").is_file(),
            })
    return info


def show(info):
    print(f"  系统：{info['system'] or '没找到 /etc/os-release'}")
    for name, text in info["versions"].items():
        print(f"  /etc/{name}：{text}")
    if info["kernels"]:
        print(f"  内核模块目录：{', '.join(info['kernels'])}")
    board = info["board"]
    if board is None:
        print("  没找到 insight_edge/board.json（不是装了采集端的板子系统？）")
    elif "error" in board:
        print(f"  {board['path']} 读不出：{board['error']}")
    else:
        print(f"  采集端：{board['path']}，板子 id {board['board_id']}，配置更新于 {board['updated']}，{board['cameras']} 路相机")
    if info["recordings"]:
        print("  板子上的录制：")
    for r in info["recordings"]:
        state = "已拷到笔记本" if r["synced"] else "还没拷"
        status = "" if r["status"] == "stopped" else f"，状态 {r['status']}（没正常停止）"
        duration = f"{r['duration_s']:.0f} s" if isinstance(r["duration_s"], (int, float)) else "时长未知"
        print(f"    {r['name']}  {duration}  {gb(r['bytes'])}  {state}{status}")


def copy_out(info, target):
    target.mkdir(parents=True, exist_ok=True)
    todo = [r for r in info["recordings"] if not r["synced"] and r["status"] == "stopped"]
    skipped = [r for r in info["recordings"] if not r["synced"] and r["status"] != "stopped"]
    for r in skipped:
        print(f"  跳过 {r['name']}：状态 {r['status']}，没正常停止")
    owner = (int(os.environ.get("SUDO_UID", -1)), int(os.environ.get("SUDO_GID", -1)))
    for r in todo:
        if (target / r["name"]).exists():
            print(f"  跳过 {r['name']}：{target} 里已经有了")
            continue
        free = shutil.disk_usage(target).free
        if free < r["bytes"] + (1 << 30):
            print(f"  跳过 {r['name']}：要 {gb(r['bytes'])} 再加 1 GB 余量，{target} 所在的盘只剩 {gb(free)}")
            continue
        staging = target / f".from-card-{r['name']}"
        shutil.rmtree(staging, ignore_errors=True)
        print(f"  拷贝 {r['name']}（{gb(r['bytes'])}）…", flush=True)
        shutil.copytree(r["folder"], staging)
        (staging / ".synced").unlink(missing_ok=True)
        if owner[0] >= 0:
            for path in [staging, *staging.rglob("*")]:
                os.chown(path, *owner)
        staging.rename(target / r["name"])
        print(f"    完成 → {target / r['name']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--copy-to", type=Path, help="把还没拷过的录制拷到这个目录（如 outputs/aruco-capture）")
    args = parser.parse_args()
    if os.geteuid() != 0:
        sys.exit("要 root（检查和挂载分区）：sudo python3 " + " ".join(sys.argv))
    disks = blockdevices()
    cards = card_disks(disks)
    if not cards:
        print("没找到读卡器里的卡。现在的磁盘：")
        for d in disks:
            print(f"  {d['path']}  {gb(int(d['size']))}  {d.get('tran') or ''} {d.get('model') or ''}")
        sys.exit(1)
    mounted_here = []
    found_root = False
    try:
        for disk in cards:
            print(f"== {disk['path']}  {gb(int(disk['size']))}  {(disk.get('model') or '').strip()} ({disk.get('tran')}) ==")
            for part in disk.get("children", []):
                label = part.get("label") or ""
                print(f"  分区 {part['path']}  {part.get('fstype') or '未知'}  {label}  {gb(int(part['size']))}"
                      + (f"  已挂载在 {part['mountpoint']}" if part.get("mountpoint") else ""))
                if part.get("fstype") != "ext4":
                    continue
                if part.get("mountpoint"):
                    print(f"    已被系统自动挂载，跳过文件系统检查（要检查先 sudo umount {part['mountpoint']}）")
                    root = Path(part["mountpoint"])
                else:
                    print(f"    文件系统检查：{fsck(part)}", flush=True)
                    root = Path(tempfile.mkdtemp(prefix="tfcard-"))
                    code, out = run("mount", "-o", "ro", part["path"], str(root))
                    if code:
                        print(f"    挂载失败：{out}")
                        root.rmdir()
                        continue
                    mounted_here.append(root)
                if not (root / "etc").is_dir():
                    continue
                found_root = True
                info = inspect_root(root)
                show(info)
                if args.copy_to:
                    copy_out(info, args.copy_to.resolve())
        if not found_root:
            print("卡上没找到 Linux 系统分区（ext4 里没有 /etc）")
    finally:
        for root in mounted_here:
            run("umount", str(root))
            try:
                root.rmdir()
            except OSError:
                pass


if __name__ == "__main__":
    main()
