"""公司 NAS for the 数据管理 page: browse, move and delete files there and
upload recordings and datasets with rsync, all over ssh with this host's own
keys (no passwords: BatchMode, so a missing key is an error, never a prompt).

Settings live in ``<output>/_nas.json``: the NAS address, the account, the
folder everything is kept under (``root``, e.g.
/mnt/nas/share-all/DMManipulationData) and its sub-folders for raw
recordings (RawData) and LeRobot datasets, one per format (LerobotV3,
LerobotV2.1). Every path the page sends is relative
to ``root`` and may not leave it.

Keys: ``ARUCO_SSH_DIR`` (the compose file mounts the host user's ~/.ssh there,
read-only) or ~/.ssh. ssh runs with ``-F /dev/null`` and its own known_hosts
file in the output folder, so the mounted folder's config and ownership do
not matter; the host key is accepted on first contact and checked after.
"""

import json
import os
import posixpath
import re
import shlex
import shutil
import subprocess
import threading
import time
import uuid
from pathlib import Path

SETTINGS = "_nas.json"
KNOWN_HOSTS = "_nas_known_hosts"
DEFAULTS = {
    "host": "192.168.0.2",
    "port": 22,
    "user": "hzDataCollect",
    "root": "/mnt/nas/share-all/DMManipulationData",
    "raw_dir": "RawData",
    "dataset_dir": "LerobotV3",  # LeRobot v3.0 datasets
    "dataset_dir_v21": "LerobotV2.1",  # LeRobot v2.x datasets
    "key": "",  # a private key file in the ssh folder; empty: every key there
}
HOST = re.compile(r"^[A-Za-z0-9]([A-Za-z0-9.-]{0,251}[A-Za-z0-9])?$|^\[?[0-9A-Fa-f:]+\]?$")
USER = re.compile(r"^[A-Za-z0-9._][A-Za-z0-9._-]{0,63}$")
NAME = re.compile(r"^[^/\x00]{1,255}$")
TIMEOUT_S = 30

# Directory listing that works with GNU find and, failing that, a plain
# POSIX shell with stat (BusyBox NAS firmware): "type\tsize\tmtime\tname".
LIST_SCRIPT = r"""
cd -- "$1" || exit 3
if find . -maxdepth 0 -printf '' >/dev/null 2>&1; then
  find . -mindepth 1 -maxdepth 1 -printf '%y\t%s\t%T@\t%f\n'
else
  for f in * .[!.]* ..?*; do
    [ -e "$f" ] || [ -L "$f" ] || continue
    if [ -d "$f" ]; then t=d; elif [ -L "$f" ]; then t=l; else t=f; fi
    printf '%s\t%s\t%s\t%s\n' "$t" "$(stat -c %s -- "$f" 2>/dev/null || echo 0)" "$(stat -c %Y -- "$f" 2>/dev/null || echo 0)" "$f"
  done
fi
echo "@@df"
df -Pk . | tail -n 1
"""


class NasError(ValueError):
    """Shown to the user as it is."""


def ssh_dir():
    return Path(os.environ.get("ARUCO_SSH_DIR") or Path.home() / ".ssh")


def private_keys(folder=None):
    """Private key files in the ssh folder: id_* without .pub, or any file
    whose <name>.pub sits next to it."""
    folder = Path(folder or ssh_dir())
    try:
        files = sorted(p for p in folder.iterdir() if p.is_file())
    except OSError:
        return []
    names = {p.name for p in files}
    return [
        p.name for p in files
        if not p.name.endswith(".pub")
        and (p.name.startswith("id_") or p.name + ".pub" in names)
        and p.name not in ("known_hosts", "authorized_keys", "config")
    ]


def check_settings(body, keys=None):
    """The settings from the page, validated: NasError for anything wrong."""
    value = {**DEFAULTS, **{k: body[k] for k in DEFAULTS if k in body}}
    value["host"] = str(value["host"]).strip()
    value["user"] = str(value["user"]).strip()
    if value["host"] and not HOST.match(value["host"]):
        raise NasError("NAS 地址只能是 IP 或主机名")
    if value["user"] and not USER.match(value["user"]):
        raise NasError("账号名只能包含字母、数字、点、下划线和短横线")
    try:
        value["port"] = int(value["port"])
    except (TypeError, ValueError):
        raise NasError("端口必须是数字") from None
    if not 1 <= value["port"] <= 65535:
        raise NasError("端口必须在 1–65535 之间")
    root = str(value["root"]).strip()
    if root:
        if not root.startswith("/"):
            raise NasError("NAS 目标目录要写绝对路径，如 /volume1/umi_data")
        root = posixpath.normpath(root)
        if root == "/":
            raise NasError("NAS 目标目录不能是根目录 /")
    value["root"] = root
    for key, label in (("raw_dir", "原始数据子目录"), ("dataset_dir", "v3.0 数据集子目录"),
                       ("dataset_dir_v21", "v2.1 数据集子目录")):
        sub = posixpath.normpath(str(value[key]).strip().strip("/") or DEFAULTS[key])
        if sub.startswith("..") or sub.startswith("/") or sub == ".":
            raise NasError(f"{label}要写目标目录下的相对路径")
        value[key] = sub
    value["key"] = str(value["key"] or "").strip()
    if value["key"] and keys is not None and value["key"] not in keys:
        raise NasError(f"ssh 目录里没有密钥 {value['key']}")
    return value


def remote_path(root, relative):
    """``relative`` under ``root``, normalised; NasError if it leaves root."""
    relative = str(relative or "").strip().lstrip("/")
    path = posixpath.normpath(posixpath.join(root, relative)) if relative else root
    if path != root and not path.startswith(root.rstrip("/") + "/"):
        raise NasError("只能操作 NAS 目标目录之内的文件")
    return path


def relative_to(root, path):
    return "" if path == root else path[len(root.rstrip("/")) + 1:]


def parse_listing(text):
    entries, free = [], None
    lines = text.splitlines()
    if "@@df" in lines:
        cut = lines.index("@@df")
        df = lines[cut + 1].split() if cut + 1 < len(lines) else []
        lines = lines[:cut]
        if len(df) >= 4 and df[1].isdigit() and df[3].isdigit():
            free = {"total_bytes": int(df[1]) * 1024, "free_bytes": int(df[3]) * 1024}
    for line in lines:
        parts = line.split("\t", 3)
        if len(parts) != 4 or parts[3] in (".", ".."):
            continue
        kind, size, mtime, name = parts
        try:
            entries.append({
                "name": name,
                "type": "dir" if kind == "d" else "link" if kind == "l" else "file",
                "size": int(float(size)) if kind != "d" else None,
                "mtime": float(mtime),
            })
        except ValueError:
            continue
    entries.sort(key=lambda e: (e["type"] != "dir", e["name"].lower()))
    return entries, free


PROGRESS = re.compile(r"([\d,]+)\s+(\d+)%\s+(\S+/s)")


def parse_progress(line):
    """rsync --info=progress2: '  1,234,567  45%   12.34MB/s    0:00:10 (...)'."""
    match = PROGRESS.search(line)
    if not match:
        return None
    return {"bytes": int(match.group(1).replace(",", "")), "percent": int(match.group(2)), "speed": match.group(3)}


def explain(stderr, settings):
    """ssh's own words turned into what to do about them."""
    text = (stderr or "").strip()
    account = f"{settings['user']}@{settings['host']}"
    if "Permission denied" in text:
        return (f"NAS 拒绝了本机的 ssh 密钥：在这台电脑上执行一次 ssh-copy-id -p {settings['port']} {account}，"
                "输入一次 NAS 密码后即可免密登录")
    if "Host key verification failed" in text or "REMOTE HOST IDENTIFICATION HAS CHANGED" in text:
        return "NAS 的主机密钥变了（重装过系统或地址换了机器）：确认无误后点“重新信任主机密钥”"
    if "Could not resolve hostname" in text:
        return f"找不到主机 {settings['host']}"
    if "Connection refused" in text:
        return f"{settings['host']}:{settings['port']} 拒绝连接：NAS 上开启 SSH 服务了吗"
    if "timed out" in text or "No route to host" in text:
        return f"连不上 {settings['host']}:{settings['port']}（超时）：检查网络和地址"
    if "rsync: command not found" in text or "rsync: not found" in text:
        return "NAS 上没有 rsync：在 NAS 上开启 rsync 服务（群晖：控制面板 → 文件服务 → rsync）"
    lines = [l for l in text.splitlines() if l.strip() and not l.startswith("Warning: Permanently added")]
    return lines[-1] if lines else "NAS 命令失败"


class Nas:
    def __init__(self, root):
        self.root = Path(root)
        self.path = self.root / SETTINGS
        self.known_hosts = self.root / KNOWN_HOSTS
        self.lock = threading.Lock()
        self.upload = None  # the current / last upload job

    # ---- settings -------------------------------------------------------
    def settings(self):
        try:
            saved = json.loads(self.path.read_text())
        except (OSError, ValueError):
            saved = {}
        return {**DEFAULTS, **{k: saved[k] for k in DEFAULTS if k in saved}}

    def describe(self):
        value = self.settings()
        folder = ssh_dir()
        return {
            **value,
            "account": self.account(value) if value["host"] and value["user"] else "",
            "configured": self.configured(value),
            "ssh_dir": str(folder),
            "keys": private_keys(folder),
            "tools": {"ssh": bool(shutil.which("ssh")), "rsync": bool(shutil.which("rsync"))},
        }

    def save(self, body):
        value = check_settings(body, private_keys())
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2))
        tmp.replace(self.path)
        return self.describe()

    @staticmethod
    def account(value):
        return f"{value['user']}@{value['host']}"

    @staticmethod
    def configured(value):
        return bool(value["host"] and value["user"] and value["root"])

    def forget_host_key(self):
        value = self.settings()
        if self.known_hosts.is_file() and shutil.which("ssh-keygen"):
            host = value["host"] if value["port"] == 22 else f"[{value['host']}]:{value['port']}"
            subprocess.run(["ssh-keygen", "-f", str(self.known_hosts), "-R", host],
                           capture_output=True, timeout=10)
        return {"forgotten": True}

    # ---- ssh ------------------------------------------------------------
    def _ready(self):
        value = self.settings()
        if not self.configured(value):
            raise NasError("请先在“NAS 连接”里填写地址、账号和目标目录并保存")
        if not shutil.which("ssh"):
            raise NasError("这台电脑（采集服务所在的容器）里没有 ssh：重建镜像后再试")
        return value

    def ssh_command(self, value):
        command = [
            "ssh", "-F", "/dev/null",
            "-o", "BatchMode=yes",
            "-o", "ConnectTimeout=8",
            "-o", "ServerAliveInterval=15",
            "-o", "StrictHostKeyChecking=accept-new",
            "-o", f"UserKnownHostsFile={self.known_hosts}",
            "-p", str(value["port"]),
        ]
        folder = ssh_dir()
        keys = [value["key"]] if value["key"] else private_keys(folder)
        for key in keys:
            command += ["-i", str(folder / key)]
        if keys:
            command += ["-o", "IdentitiesOnly=yes"]
        return command

    def run(self, value, script, *args, timeout=TIMEOUT_S):
        """``sh -c script sh args...`` on the NAS (whatever its login shell)."""
        remote = " ".join(["sh", "-c", shlex.quote(script), "sh", *map(shlex.quote, args)])
        try:
            result = subprocess.run(
                [*self.ssh_command(value), self.account(value), remote],
                capture_output=True, text=True, timeout=timeout,
            )
        except subprocess.TimeoutExpired:
            raise NasError(f"NAS 在 {timeout} 秒内没有响应") from None
        if result.returncode == 255:
            raise NasError(explain(result.stderr, value))
        return result

    # ---- operations -----------------------------------------------------
    def test(self):
        value = self._ready()
        result = self.run(value, 'mkdir -p -- "$1" && cd -- "$1" && df -Pk . | tail -n 1 && '
                                 '(command -v rsync >/dev/null && echo rsync=yes || echo rsync=no)',
                          value["root"])
        if result.returncode:
            raise NasError(f"已登录 NAS，但目标目录不可用：{explain(result.stderr, value)}")
        _, free = parse_listing("@@df\n" + result.stdout)
        return {"ok": True, "account": self.account(value), "root": value["root"],
                "space": free, "rsync": "rsync=yes" in result.stdout}

    def list(self, relative=""):
        value = self._ready()
        path = remote_path(value["root"], relative)
        result = self.run(value, LIST_SCRIPT, path)
        if result.returncode == 3:
            if not relative:
                raise NasError(f"NAS 上没有目录 {path}：点“测试连接”会自动创建")
            raise NasError(f"NAS 上没有目录 {path}")
        if result.returncode:
            raise NasError(explain(result.stderr, value))
        entries, free = parse_listing(result.stdout)
        return {"path": relative_to(value["root"], path), "root": value["root"],
                "entries": entries, "space": free, "account": self.account(value)}

    def size(self, relative):
        value = self._ready()
        path = remote_path(value["root"], relative)
        result = self.run(value, 'du -sk -- "$1" | cut -f1', path, timeout=300)
        if result.returncode or not result.stdout.strip().isdigit():
            raise NasError(explain(result.stderr, value))
        return {"path": relative_to(value["root"], path), "size": int(result.stdout.strip()) * 1024}

    def mkdir(self, relative):
        value = self._ready()
        path = remote_path(value["root"], relative)
        result = self.run(value, 'mkdir -p -- "$1"', path)
        if result.returncode:
            raise NasError(explain(result.stderr, value))
        return {"path": relative_to(value["root"], path)}

    def move(self, sources, folder, name=None):
        """Move ``sources`` into ``folder`` (both relative to root); one source
        may get a new ``name`` (rename when the folder is its own)."""
        value = self._ready()
        root = value["root"]
        if not sources:
            raise NasError("请先选择要移动的文件")
        if name is not None and len(sources) != 1:
            raise NasError("一次只能重命名一个文件")
        if name is not None and (not NAME.match(name) or name in (".", "..")):
            raise NasError("名称不能为空，也不能包含 /")
        target_dir = remote_path(root, folder)
        moves = []
        for source in sources:
            src = remote_path(root, source)
            if src == root:
                raise NasError("不能移动目标目录本身")
            dst = posixpath.join(target_dir, name if name is not None else posixpath.basename(src))
            if dst == src:
                continue
            if dst.startswith(src + "/"):
                raise NasError(f"不能把 {posixpath.basename(src)} 移到它自己里面")
            moves += [src, dst]
        if not moves:
            return {"moved": 0}
        script = (
            'mkdir -p -- "$0" || exit 1; '
            'while [ $# -gt 0 ]; do '
            'if [ -e "$2" ] || [ -L "$2" ]; then echo "已存在：$2" >&2; exit 17; fi; '
            'mv -- "$1" "$2" || exit 1; shift 2; done'
        )
        remote = " ".join(["sh", "-c", shlex.quote(script), shlex.quote(target_dir), *map(shlex.quote, moves)])
        result = self._raw(value, remote)
        if result.returncode == 17:
            raise NasError(f"目标位置已有同名文件：{result.stderr.strip().removeprefix('已存在：')}")
        if result.returncode:
            raise NasError(explain(result.stderr, value))
        return {"moved": len(moves) // 2}

    def delete(self, paths, confirm):
        """Delete ``paths`` (relative to root) for good. ``confirm`` must be
        the account (user@host) typed by the user."""
        value = self._ready()
        if str(confirm or "").strip() != self.account(value):
            raise NasError(f"确认信息不对：请输入 NAS 账号 {self.account(value)}")
        if not paths:
            raise NasError("请先选择要删除的文件")
        targets = []
        for relative in paths:
            path = remote_path(value["root"], relative)
            if path == value["root"]:
                raise NasError("不能删除目标目录本身")
            targets.append(path)
        remote = " ".join(["rm", "-rf", "--", *map(shlex.quote, targets)])
        result = self._raw(value, remote, timeout=600)
        if result.returncode:
            raise NasError(explain(result.stderr, value))
        return {"deleted": len(targets)}

    def dataset_folder(self, value, version):
        """The sub-folder a dataset of LeRobot ``version`` goes to."""
        return value["dataset_dir_v21"] if str(version).lstrip("v").startswith("2") else value["dataset_dir"]

    def present(self):
        """Names already in the raw / dataset sub-folders (for the 已上传 tags)."""
        value = self._ready()
        raw = remote_path(value["root"], value["raw_dir"])
        v30 = remote_path(value["root"], value["dataset_dir"])
        v21 = remote_path(value["root"], value["dataset_dir_v21"])
        result = self.run(
            value,
            'for d in "$@"; do ls -1A -- "$d" 2>/dev/null; echo "@@sep"; done; true',
            raw, v30, v21,
        )
        if result.returncode:
            raise NasError(explain(result.stderr, value))
        parts = [[n for n in part.splitlines() if n] for part in result.stdout.split("@@sep\n")]
        parts += [[]] * (3 - len(parts))
        return {"raw": parts[0], "datasets": sorted(set(parts[1]) | set(parts[2]))}

    def _raw(self, value, remote, timeout=TIMEOUT_S):
        try:
            result = subprocess.run([*self.ssh_command(value), self.account(value), remote],
                                    capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            raise NasError(f"NAS 在 {timeout} 秒内没有响应") from None
        if result.returncode == 255:
            raise NasError(explain(result.stderr, value))
        return result

    # ---- transfers: upload (this host -> NAS) and download (NAS -> here) ----
    # One at a time; self.upload holds the current / last one (its
    # "direction" says which way).
    def upload_status(self):
        job = self.upload
        if job is None:
            return {"running": False}
        return {k: v for k, v in job.items() if not k.startswith("_")}

    def _new_job(self, value, direction, kind, names, targets):
        with self.lock:
            if self.upload and self.upload["running"]:
                raise NasError("已有上传或下载在进行，请等它结束")
            job = {
                "id": uuid.uuid4().hex[:8], "running": True, "direction": direction, "kind": kind,
                "target": targets[0], "targets": sorted(set(targets)),
                "account": self.account(value),
                "names": names, "index": 0, "current": names[0],
                "percent": 0, "fraction": 0.0, "bytes": 0, "speed": "", "done": [],
                "error": None, "cancelled": False, "started": time.time(), "finished": None,
                "_proc": None,
            }
            self.upload = job
        return job

    def start_upload(self, kind, items, folder=None):
        """rsync ``items`` ([(name, local folder)] for raw recordings, or
        [(name, local folder, LeRobot version)] for datasets) to the NAS, one
        after another, in a background thread: into ``folder`` (relative to
        root) when given, else the raw sub-folder or the dataset sub-folder
        of that version."""
        value = self._ready()
        if not shutil.which("rsync"):
            raise NasError("这台电脑（采集服务所在的容器）里没有 rsync：重建镜像后再试")
        if not items:
            raise NasError("请先选择要上传的内容")

        def target(item):
            if folder is not None:
                return remote_path(value["root"], folder)
            sub = value["raw_dir"] if kind == "raw" else self.dataset_folder(value, item[2])
            return remote_path(value["root"], sub)

        items = [(item[0], item[1], target(item)) for item in items]
        job = self._new_job(value, "upload", kind, [i[0] for i in items], [i[2] for i in items])
        threading.Thread(target=self._upload, args=(job, value, items), daemon=True).start()
        return self.upload_status()

    def start_download(self, kind, paths, local_root, marker):
        """rsync the NAS folders ``paths`` (relative to root) into
        ``local_root``, each first into a hidden ``.<name>.part`` folder that
        becomes ``<name>`` once complete (a cancelled one resumes there). Each
        must be a folder holding ``marker`` (session.json for a recording,
        meta/info.json for a dataset) and its name must be free here."""
        value = self._ready()
        if not shutil.which("rsync"):
            raise NasError("这台电脑（采集服务所在的容器）里没有 rsync：重建镜像后再试")
        if not paths:
            raise NasError("请先在 NAS 文件里勾选要下载的文件夹")
        local_root = Path(local_root)
        items = []
        for relative in paths:
            path = remote_path(value["root"], relative)
            if path == value["root"]:
                raise NasError("不能下载整个目标目录")
            name = posixpath.basename(path)
            if not re.fullmatch(r"[A-Za-z0-9_-]{1,120}", name):
                raise NasError(f"{name}：本机只接受字母、数字、下划线和短横线组成的名称，先在 NAS 上重命名")
            if (local_root / name).exists():
                raise NasError(f"本机已有 {name}，先删除或重命名本机的那份")
            items.append((name, path))
        checks = " ".join(f'[ -f {shlex.quote(p + "/" + marker)} ] || echo {shlex.quote(n)};' for n, p in items)
        result = self._raw(value, checks)
        missing = [line for line in result.stdout.splitlines() if line]
        if missing:
            what = "录制（缺少 session.json）" if marker == "session.json" else "LeRobot 数据集（缺少 meta/info.json）"
            raise NasError(f"{'、'.join(missing)} 不是{what}")
        job = self._new_job(value, "download", kind, [n for n, _ in items], [str(local_root)])
        threading.Thread(target=self._download, args=(job, value, items, local_root), daemon=True).start()
        return self.upload_status()

    def cancel_upload(self):
        job = self.upload
        if not job or not job["running"]:
            return self.upload_status()
        job["cancelled"] = True
        proc = job.get("_proc")
        if proc and proc.poll() is None:
            proc.terminate()
        return self.upload_status()

    def _rsync(self, job, value, index, count, source, destination):
        """One rsync with its progress in ``job``; returns its stderr on failure."""
        command = [
            "rsync", "-a", "--partial", "--info=progress2", "--no-inc-recursive",
            "--protect-args", "-e", shlex.join(self.ssh_command(value)), source, destination,
        ]
        proc = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        job["_proc"] = proc
        errors = []
        reader = threading.Thread(target=lambda: errors.append(proc.stderr.read().decode(errors="replace")),
                                  daemon=True)
        reader.start()
        buffer = b""
        while True:
            chunk = proc.stdout.read1(4096) if hasattr(proc.stdout, "read1") else proc.stdout.read(4096)
            if not chunk:
                break
            buffer += chunk
            *lines, buffer = re.split(rb"[\r\n]", buffer)
            for line in lines:
                progress = parse_progress(line.decode(errors="replace"))
                if progress:
                    job.update(progress)
                    job["fraction"] = (index + progress["percent"] / 100) / count
        proc.wait()
        reader.join(5)
        return None if proc.returncode == 0 else "".join(errors)

    def _run_job(self, job, body):
        try:
            body()
        except NasError as exc:
            job["error"] = str(exc)
        except Exception as exc:  # noqa: BLE001 - shown on the page
            job["error"] = f"{type(exc).__name__}: {exc}"
        finally:
            job.update(running=False, finished=time.time(), _proc=None)

    def _upload(self, job, value, items):
        def body():
            made = self.run(value, 'mkdir -p -- "$@"', *job["targets"])
            if made.returncode:
                raise NasError(explain(made.stderr, value))
            for index, (name, local, target) in enumerate(items):
                if job["cancelled"]:
                    return
                job.update(index=index, current=name, target=target, percent=0, bytes=0, speed="")
                failed = self._rsync(job, value, index, len(items), str(Path(local)), f"{self.account(value)}:{target}/")
                if job["cancelled"]:
                    return
                if failed is not None:
                    raise NasError(f"{name} 上传失败：{explain(failed, value)}")
                job["done"].append(name)
                job.update(percent=100, fraction=(index + 1) / len(items))
        self._run_job(job, body)

    def _download(self, job, value, items, local_root):
        def body():
            for index, (name, path) in enumerate(items):
                if job["cancelled"]:
                    return
                job.update(index=index, current=name, percent=0, bytes=0, speed="")
                part = local_root / f".{name}.part"
                part.mkdir(parents=True, exist_ok=True)
                failed = self._rsync(job, value, index, len(items), f"{self.account(value)}:{path}/", f"{part}/")
                if job["cancelled"]:
                    return
                if failed is not None:
                    raise NasError(f"{name} 下载失败：{explain(failed, value)}")
                if (local_root / name).exists():
                    raise NasError(f"{name} 下载完了，但本机这时已有同名的（留在 {part.name}）")
                part.rename(local_root / name)
                job["done"].append(name)
                job.update(percent=100, fraction=(index + 1) / len(items))
        self._run_job(job, body)
