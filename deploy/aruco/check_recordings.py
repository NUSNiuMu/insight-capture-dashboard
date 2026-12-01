#!/usr/bin/env python3
"""检查录制的 SQLite 数据库有没有损坏，并修复坏掉的。页面上报「database disk image is malformed」
就是某条录制的数据库坏了：capture.sqlite3（录到的原始数据）或 pose_offline.sqlite3（离线重算结果）。

在仓库根目录运行（录制目录里的文件是容器建的，要 sudo）：
  sudo python3 deploy/aruco/check_recordings.py                  # 检查全部录制，从新到旧
  sudo python3 deploy/aruco/check_recordings.py 名称 [名称 …]     # 只查这几条
  sudo python3 deploy/aruco/check_recordings.py --repair 名称     # 修复这条
  sudo python3 deploy/aruco/check_recordings.py --repair          # 检查全部，修复查出来坏的

修复 capture.sqlite3：不经过已经坏掉的索引结构，直接逐页读出每一行完好的数据（行号、时间、内容都不变），
写成新文件，校验通过后换上；原文件改名为 capture.sqlite3.malformed 留作备份，页面上确认没问题后可以删掉。
坏掉的页上的行救不回来，结果里会列出每路数据还剩多少、最大的断档在哪。
pose_offline.sqlite3 坏了就移开（改名 .malformed），在页面上对这条录制重新离线重算即可。
修复时这条录制不要在页面上导出或离线重算。
"""
import argparse
import bisect
import json
import math
import mmap
import os
import re
import shutil
import sqlite3
import statistics
import struct
import sys
import time
from collections import defaultdict
from contextlib import closing
from pathlib import Path
from urllib.parse import quote

CAPTURE, OFFLINE = "capture.sqlite3", "pose_offline.sqlite3"
SCHEMA = (
    "CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)",
    "CREATE INDEX sample_time ON samples(kind,name,t)",
)
MAGIC = b"SQLite format 3\x00"
JPEG_KINDS = {"image", "infrared"}
JSON_KINDS = {"vio", "gripper", "pose"}
KIND = re.compile(r"[a-z_]{1,32}")
TTY = sys.stdout.isatty()
_line_open = False


def gb(n):
    return f"{n / 1e9:.1f} GB"


def status(text):
    """A progress line, rewritten in place on a terminal."""
    global _line_open
    if TTY:
        print("\r" + text + "\033[K", end="", flush=True)
        _line_open = True


def end_status():
    global _line_open
    if _line_open:
        print("\r\033[K", end="")
        _line_open = False


def default_root():
    for root in (Path("outputs/aruco-capture"), Path("/app/outputs/aruco-capture")):
        if root.is_dir():
            return root
    sys.exit("找不到 outputs/aruco-capture：在仓库根目录运行，或用 --root 指定录制目录")


def recordings(root, names):
    if names:
        paths = [root / name for name in names]
        for path in paths:
            if not (path / "session.json").is_file():
                sys.exit(f"没有这条录制：{path}")
        return paths
    rows = []
    for meta in root.glob("*/session.json"):
        try:
            started = json.loads(meta.read_text()).get("started_unix_ns") or 0
        except (OSError, ValueError):
            started = 0
        rows.append((started or meta.stat().st_mtime_ns, meta.parent.name, meta.parent))
    return [path for _, _, path in sorted(rows, reverse=True)]


def origin(path):
    """Where the recording came from and whether it was cut off, from its session.json."""
    try:
        meta = json.loads((path / "session.json").read_text())
    except (OSError, ValueError) as exc:
        return f"session.json 读不出来：{exc}"
    text = "板子录制" if "board_monotonic" in str(meta.get("clock", "")) else "本机录制"
    if meta.get("error"):
        text += "；" + str(meta["error"])[:120]
    return text


def side_files(db):
    return [Path(str(db) + s) for s in ("-journal", "-wal", "-shm") if Path(str(db) + s).exists()]


def check(db):
    """What is wrong with this database file, as a list of lines (empty when nothing is)."""
    problems, size = [], db.stat().st_size
    if size == 0:
        return ["空文件，没有任何数据"]
    try:
        with open(db, "rb") as f:
            head = f.read(100)
    except PermissionError:
        return ["没有权限读：用 sudo 运行"]
    if head[:16] == MAGIC:
        page = int.from_bytes(head[16:18], "big")
        page = 65536 if page == 1 else page
        # The page count in the header is only kept up to date when these two match.
        if head[24:28] == head[92:96]:
            pages = int.from_bytes(head[28:32], "big")
            if pages * page > size:
                problems.append(f"文件不完整：末尾缺了 {(pages * page - size) / 1e6:.0f} MB（拷贝没拷完？）")
    else:
        problems.append("文件开头不是 SQLite 数据库的文件头")
    try:
        with closing(sqlite3.connect(f"file:{quote(str(db))}?mode=ro", uri=True)) as conn:
            found = [row[0] for row in conn.execute("PRAGMA integrity_check(3)")]
        if found != ["ok"]:
            # Newer SQLite returns all messages in one row, under a "*** in database main ***" line.
            problems += [line for row in found for line in str(row).splitlines() if not line.startswith("***")]
    except sqlite3.Error as exc:
        problems.append(str(exc))
    if problems:
        problems[:0] = [f"旁边有写入中断留下的 {p.name}" for p in side_files(db) if not p.name.endswith("-shm")]
    return problems


# ---- salvage: read the table's leaf pages directly, the way SQLite's own ".recover" does


def varint(buf, i):
    value = 0
    for k in range(8):
        byte = buf[i + k]
        value = (value << 7) | (byte & 0x7F)
        if byte < 0x80:
            return value, i + k + 1
    return (value << 8) | buf[i + 8], i + 9


def record(payload):
    """The column values of one SQLite record, or None if it is not a well-formed 5-column record."""
    size, i = varint(payload, 0)
    if not 2 <= size <= len(payload):
        return None
    types = []
    while i < size:
        kind, i = varint(payload, i)
        types.append(kind)
    if i != size or len(types) != 5:
        return None
    values, at = [], size
    for kind in types:
        if kind == 0:
            value, n = None, 0
        elif 1 <= kind <= 6:
            n = (1, 2, 3, 4, 6, 8)[kind - 1]
            value = int.from_bytes(payload[at:at + n], "big", signed=True)
        elif kind == 7:
            n = 8
            value = struct.unpack(">d", payload[at:at + 8])[0]
        elif kind in (8, 9):
            value, n = kind - 8, 0
        elif kind >= 12:
            n = (kind - 12) // 2
            value = payload[at:at + n]
            if kind % 2:
                value = value.decode("utf-8")
        else:
            return None
        if at + n > len(payload):
            return None
        values.append(value)
        at += n
    return values if at == len(payload) else None


def plausible(values):
    """A samples row (kind, name, t, stamp_ns, payload) whose contents look intact."""
    kind, name, t, stamp, payload = values
    if not (isinstance(kind, str) and KIND.fullmatch(kind) and isinstance(name, str) and len(name) <= 64
            and name.isprintable() and isinstance(t, (int, float)) and math.isfinite(t) and -10 <= t <= 1e6
            and (stamp is None or isinstance(stamp, int)) and (payload is None or isinstance(payload, (bytes, str)))):
        return False
    if kind in JPEG_KINDS:
        return isinstance(payload, bytes) and payload[:2] == b"\xff\xd8"
    if kind in JSON_KINDS:
        try:
            json.loads(payload)
        except (TypeError, ValueError):
            return False
    return True


def head_values(buf, total):
    """(kind, name, t, stamp_ns) of a samples record from its first bytes (a cell's local part
    always holds them), or None if this is not a 5-column record of `total` bytes."""
    size, i = varint(buf, 0)
    if not 2 <= size <= min(len(buf), 64):
        return None
    types = []
    while i < size:
        kind, i = varint(buf, i)
        types.append(kind)
    if i != size or len(types) != 5:
        return None
    lengths = []
    for kind in types:
        if kind in (0, 8, 9):
            lengths.append(0)
        elif 1 <= kind <= 6:
            lengths.append((1, 2, 3, 4, 6, 8)[kind - 1])
        elif kind == 7:
            lengths.append(8)
        elif kind >= 12:
            lengths.append((kind - 12) // 2)
        else:
            return None
    if size + sum(lengths) != total:
        return None
    values, at = [], size
    for kind, n in zip(types[:4], lengths[:4]):
        if at + n > len(buf):
            return None
        raw = bytes(buf[at:at + n])
        if kind == 0:
            value = None
        elif 1 <= kind <= 6:
            value = int.from_bytes(raw, "big", signed=True)
        elif kind == 7:
            value = struct.unpack(">d", raw)[0]
        elif kind in (8, 9):
            value = kind - 8
        elif kind % 2:
            value = sys.intern(raw.decode("utf-8"))
        else:
            value = raw
        values.append(value)
        at += n
    kind, name, t, stamp = values
    if not (isinstance(kind, str) and KIND.fullmatch(kind) and isinstance(name, str) and len(name) <= 64
            and name.isprintable() and isinstance(t, (int, float)) and math.isfinite(t) and -10 <= t <= 1e6
            and (stamp is None or isinstance(stamp, int))):
        return None
    return values


def jpeg_end(data, strict):
    """The JPEG end marker: the last two bytes (strict), or near the end after zero padding
    (some cameras pad a frame)."""
    return data[-2:] == b"\xff\xd9" if strict else b"\xff\xd9" in data.rstrip(b"\x00")[-64:]


# How far a row's (source stamp - recording time) may sit from its stream's usual value. Within
# one recording it barely moves; a page left over from another recording on the card is off by
# at least the time between the two recordings' starts.
STAMP_TOLERANCE_NS = 5_000_000_000


def salvage(db, out):
    """Every intact samples row of `db`, with its rowid, into the new database `out`: the
    table's leaf pages are read directly, not through the (damaged) b-tree.

    A bad card can also hand back an old block where a write was lost, so a page in the file
    may hold rows of an earlier recording. Those are told apart by their timestamps: within a
    recording each stream's source stamp minus its recording time is nearly constant, and a
    whole page whose rows disagree with that is dropped (pages with no stamped rows must fit
    in time between their neighbours). Returns counts: unreadable cells, rows dropped as
    belonging elsewhere, and whether the check could be made at all."""
    size = db.stat().st_size
    with open(db, "rb") as f:
        head = f.read(100)
        mm = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
    page = int.from_bytes(head[16:18], "big") if head[:16] == MAGIC else 4096
    page = 65536 if page == 1 else page
    if page < 512 or page & (page - 1):
        page = 4096
    usable = page - (head[20] if head[:16] == MAGIC else 0)
    pages = size // page
    max_local, min_local = usable - 35, (usable - 12) * 32 // 255 - 23
    pending = (1 << 30) // page + 1  # the page holding SQLite's lock byte: never used, skipped
    released = [0]

    def release(upto):
        """Let go of the mapping well behind `upto` (memory only; a page needed again is reread)."""
        upto = (upto - (128 << 20)) // mmap.PAGESIZE * mmap.PAGESIZE
        if upto - released[0] >= 512 << 20 and hasattr(mm, "madvise"):
            mm.madvise(mmap.MADV_DONTNEED, released[0], upto - released[0])
            released[0] = upto

    def local_part(at, end):
        """(rowid, total size, start and length of the local payload) of the cell at `at`."""
        total, i = varint(mm, at)
        rowid, i = varint(mm, i)
        if total > 1 << 30:
            return None
        if total <= max_local:
            local = total
        else:
            k = min_local + (total - min_local) % (usable - 4)
            local = k if k <= max_local else min_local
        if i + local + (4 if local < total else 0) > end:
            return None
        return (rowid - (1 << 64) if rowid >= 1 << 63 else rowid), total, i, local

    def payload(at, end):
        found = local_part(at, end)
        if found is None:
            return None
        _, total, i, local = found
        parts = [mm[i:i + local]]
        if local < total:  # the rest is on a chain of overflow pages
            nxt, left, seen = int.from_bytes(mm[i + local:i + local + 4], "big"), total - local, set()
            previous = None
            while left > 0:
                if not 2 <= nxt <= pages or nxt in seen:
                    return None
                # Rows were only ever appended, so each chain runs through consecutive pages:
                # a jump means a page in it holds someone else's data.
                if previous is not None and nxt != previous + 1 and not (previous + 1 == pending and nxt == previous + 2):
                    return None
                previous = nxt
                seen.add(nxt)
                base = (nxt - 1) * page
                take = min(usable - 4, left)
                parts.append(mm[base + 4:base + 4 + take])
                left -= take
                nxt = int.from_bytes(mm[base:base + 4], "big")
            if nxt != 0:
                return None
        return b"".join(parts)

    # 1. Every cell of every table-leaf page (page 1 holds the schema; leaves start with 0x0D).
    cells, bad, shown, start = [], 0, 0.0, time.monotonic()
    for number in range(2, pages + 1):
        base = (number - 1) * page
        release(base)
        if mm[base] != 0x0D:
            continue
        count, end = int.from_bytes(mm[base + 3:base + 5], "big"), base + usable
        if not 0 < count <= (usable - 8) // 2:
            continue
        for c in range(count):
            offset = int.from_bytes(mm[base + 8 + 2 * c:base + 10 + 2 * c], "big")
            values = None
            if 8 + 2 * count <= offset < usable:
                try:
                    found = local_part(base + offset, end)
                    if found:
                        values = head_values(mm[found[2]:found[2] + min(found[3], 256)], found[1])
                except (IndexError, ValueError, struct.error):
                    values = None
            if values is None:
                bad += 1
                continue
            cells.append((found[0], number, base + offset, end, *values))
        if time.monotonic() - shown >= 1:
            shown = time.monotonic()
            status(f"  已扫 {gb(base)} / {gb(size)}（{100 * base / max(size, 1):.0f}%），找到 {len(cells):,} 行，"
                   f"{time.monotonic() - start:.0f} 秒")
    end_status()

    # 2. Which pages are this recording's.
    offsets = defaultdict(list)
    for rowid, number, at, end, kind, name, t, stamp in cells:
        if stamp:
            offsets[(kind, name)].append(stamp - round(t * 1e9))
    usual = {key: statistics.median_low(v) for key, v in offsets.items() if len(v) >= 20}
    votes = defaultdict(lambda: [0, 0])
    for rowid, number, at, end, kind, name, t, stamp in cells:
        if stamp and (kind, name) in usual:
            votes[number][abs(stamp - round(t * 1e9) - usual[(kind, name)]) > STAMP_TOLERANCE_NS] += 1
    own = {number for number, (yes, no) in votes.items() if yes > no}
    times = sorted((rowid, t) for rowid, number, at, end, kind, name, t, stamp in cells if number in own)
    rowids = [r for r, _ in times]

    def fits(rowid, t):
        """A row from a page without stamped rows: in time with this recording's rows next to it."""
        k = bisect.bisect_left(rowids, rowid)
        near = [times[j][1] for j in (k - 1, k) if 0 <= j < len(times) and abs(times[j][0] - rowid) <= 1000]
        return bool(near) and min(near) - 2 <= t <= max(near) + 2

    chosen, foreign = {}, 0
    for cell in cells:
        rowid, number = cell[0], cell[1]
        if usual and number not in own and (number in votes or not fits(rowid, cell[6])):
            foreign += 1
            continue
        if rowid not in chosen or (number in own and chosen[rowid][1] not in own):
            chosen[rowid] = cell
    del cells

    # 3. Their payloads, into the new database. A JPEG ends with its end marker: if a stream's
    # frames do (checked on a sample), one that does not got its last page from elsewhere.
    todo = sorted(chosen.values(), key=lambda c: c[2])
    by_stream = defaultdict(list)
    for cell in todo:
        if cell[4] in JPEG_KINDS:
            by_stream[(cell[4], cell[5])].append(cell)
    ends = {}  # stream -> strict or not
    for key, group in by_stream.items():
        sample = [payload(c[2], c[3]) for c in group[::max(1, len(group) // 100)]]
        sample = [data for data in sample if data]
        for strict in (True, False):
            if sample and sum(jpeg_end(data, strict) for data in sample) >= 0.95 * len(sample):
                ends[key] = strict
                break
    out.unlink(missing_ok=True)
    rows = 0
    with closing(sqlite3.connect(str(out))) as conn:
        conn.execute("PRAGMA journal_mode=OFF")
        conn.execute("PRAGMA synchronous=OFF")
        conn.execute(SCHEMA[0])
        insert = "INSERT INTO samples(rowid,kind,name,t,stamp_ns,payload) VALUES(?,?,?,?,?,?)"
        batch, held, shown = [], 0, 0.0
        released[0] = 0
        for k, (rowid, number, at, end, kind, name, *_) in enumerate(todo):
            release(at)
            try:
                data = payload(at, end)
                values = data is not None and record(data)
            except (IndexError, ValueError, struct.error):
                values = None
            if not values or not plausible(values) or ((kind, name) in ends and not jpeg_end(data, ends[(kind, name)])):
                bad += 1
                continue
            batch.append((rowid, *values))
            held += len(data)
            if len(batch) >= 512 or held >= 64 << 20:
                conn.executemany(insert, batch)
                conn.commit()
                rows += len(batch)
                batch, held = [], 0
            if time.monotonic() - shown >= 1:
                shown = time.monotonic()
                status(f"  写入新文件 {k:,} / {len(todo):,} 行")
        conn.executemany(insert, batch)
        conn.commit()
        end_status()
        status("  建索引…")
        conn.execute(SCHEMA[1])
        conn.commit()
        end_status()
    mm.close()
    return {"bad": bad, "foreign": foreign, "checked": bool(usual)}


def streams(conn):
    """Per stream: rows, first and last time, and its largest gap (length, where)."""
    result, current, last = {}, None, None
    for kind, name, t in conn.execute("SELECT kind,name,t FROM samples ORDER BY kind,name,t"):
        key = f"{kind}/{name}"
        if key != current:
            current, last = key, None
            result[key] = [0, t, t, 0.0, t]
        entry = result[key]
        entry[0] += 1
        entry[2] = t
        if last is not None and t - last > entry[3]:
            entry[3], entry[4] = t - last, last
        last = t
    return result


def aside(path):
    """A free name to keep a damaged file under: path.malformed (or .malformed2, …)."""
    target, n = path.with_name(path.name + ".malformed"), 2
    while target.exists():
        target, n = path.with_name(f"{path.name}.malformed{n}"), n + 1
    return target


def repair_capture(path):
    db = path / CAPTURE
    # A -wal or hot -journal next to it: let SQLite finish the interrupted write first
    # (opening it read-write rolls a journal back; the checkpoint folds a WAL in).
    if any(not p.name.endswith("-shm") for p in side_files(db)):
        print("  先让 SQLite 处理写入中断留下的 -wal / -journal")
        with closing(sqlite3.connect(str(db))) as conn:
            for sql in ("SELECT count(*) FROM sqlite_master", "PRAGMA wal_checkpoint(TRUNCATE)"):
                try:
                    conn.execute(sql).fetchall()
                except sqlite3.Error:
                    pass
        if not check(db):
            print("  修好了：只是中断的写入没处理完，数据完整")
            return True
    size = db.stat().st_size
    free = shutil.disk_usage(path).free
    if free < size + (1 << 30):
        print(f"  ！空间不够：新文件要约 {gb(size)}（再留 1 GB），{path} 所在的盘只剩 {gb(free)}。腾出空间再修")
        return False
    out = path / (CAPTURE + ".salvage")
    start = time.monotonic()
    print(f"  逐页读出完好的数据，写成新文件（{gb(size)}）")
    try:
        result = salvage(db, out)
    except BaseException as exc:  # interrupted too: never leave a half-written copy behind
        end_status()
        out.unlink(missing_ok=True)
        if not isinstance(exc, (OSError, sqlite3.Error)):
            raise
        print(f"  ！救数据失败：{exc}" + ("（用 sudo 运行）" if isinstance(exc, PermissionError) else ""))
        return False
    problems = check(out)
    if problems:
        out.unlink(missing_ok=True)
        print("  ！新文件校验不过，没有换上：" + "；".join(problems[:3]))
        return False
    with closing(sqlite3.connect(f"file:{quote(str(out))}?mode=ro", uri=True)) as conn:
        count, top = conn.execute("SELECT COUNT(*), MAX(rowid) FROM samples").fetchone()
        per_stream = streams(conn)
    if not count:
        out.unlink(missing_ok=True)
        print("  ！一行都没救出来，原文件没动")
        return False
    st = db.stat()
    os.chown(out, st.st_uid, st.st_gid)
    os.chmod(out, st.st_mode & 0o777)
    backup = aside(db)
    # A -journal / -wal belongs to the old file and must never sit next to the new one.
    for extra in side_files(db):
        os.replace(extra, backup.with_name(backup.name + extra.name[len(CAPTURE):]))
    try:
        os.link(db, backup)  # then swap the new file in under the name in one step
    except OSError:
        os.replace(db, backup)
    os.replace(out, db)
    try:
        duration = float(json.loads((path / "session.json").read_text()).get("duration_s") or 0)
    except (OSError, ValueError):
        duration = 0.0
    # Rowids run 1, 2, 3, … as rows were written: missing ones below the last are rows lost.
    lost = max(0, (top or 0) - count)
    end = max(last for _, _, last, _, _ in per_stream.values())
    losses = ([f"中间丢了约 {lost:,} 行"] if lost else []) + (
        [f"数据只到 {end:.1f} 秒，末尾缺了 {duration - end:.1f} 秒"] if duration - end > 1 else [])
    print(f"  救出 {count:,} 行（{'；'.join(losses) or '没有丢数据'}），用了 {time.monotonic() - start:.0f} 秒")
    if result["foreign"]:
        print(f"  另外丢掉了 {result['foreign']:,} 行不属于这条录制的数据：时间戳对不上，是卡上以前别的录制留下的旧数据。"
              "图像帧最后 4 KB 被旧数据换掉的，文件结构上分辨不出来，可能有少量帧底部花屏")
    elif not result["checked"]:
        print("  （这条录制没有带时间戳的数据，没法核对每行是不是这条录制的）")
    print(f"  各路数据（录制长 {duration:.1f} 秒）：")
    for key, (n, first, last, gap, at) in per_stream.items():
        print(f"    {key:<24} {n:>8,} 行  {first:7.1f}–{last:7.1f} 秒  最大断档 {gap:.2f} 秒（{at:.1f} 秒处）")
    print(f"  原文件改名为 {backup.name}：页面上确认这条没问题后可以删掉，腾出 {gb(st.st_size)}")
    return True


def repair_offline(path):
    backup = aside(path / OFFLINE)
    os.replace(path / OFFLINE, backup)
    print(f"  {OFFLINE} 是离线重算的结果，已移开（{backup.name}）：在页面上对这条录制重新离线重算")
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="*", help="录制名称（文件夹名）；不写就检查全部")
    parser.add_argument("--repair", action="store_true", help="修复检查出来坏的")
    parser.add_argument("--root", type=Path, help="录制目录（默认 outputs/aruco-capture）")
    args = parser.parse_args()
    root = args.root or default_root()
    paths = recordings(root, args.names)
    if not paths:
        sys.exit(f"{root} 下没有录制")
    total = sum((p / name).stat().st_size for p in paths for name in (CAPTURE, OFFLINE) if (p / name).is_file())
    print(f"== 检查 {root} 下 {len(paths)} 条录制（数据库共 {gb(total)}），从新到旧 ==")
    damaged = []
    for path in paths:
        files = [name for name in (CAPTURE, OFFLINE) if (path / name).is_file()]
        size = sum((path / name).stat().st_size for name in files)
        status(f"  检查 {path.name}（{gb(size)}）…")
        found = {name: check(path / name) for name in files}
        if CAPTURE not in files:
            found[CAPTURE] = ["没有 capture.sqlite3"]
        end_status()
        if not any(found.values()):
            print(f"  正常  {path.name}  {gb(size)}")
            continue
        damaged.append((path, found))
        print(f"  损坏  {path.name}  {gb(size)}  {origin(path)}")
        for name, problems in found.items():
            if problems:
                print(f"        {name}：" + "；".join(line[:100] for line in problems[:3])
                      + (" …" if len(problems) > 3 else ""))
    print(f"\n== {len(paths)} 条里 {len(damaged)} 条有问题 ==")
    if not damaged:
        return
    if not args.repair:
        names = " ".join(path.name for path, _ in damaged)
        print(f"修复（原文件留作备份）：sudo python3 deploy/aruco/check_recordings.py --repair {names}")
        return
    failed = []
    for path, found in damaged:
        print(f"\n== 修复 {path.name} ==")
        ok = True
        if found.get(CAPTURE):
            if not (path / CAPTURE).is_file():
                print("  ！没有 capture.sqlite3，没法修")
                ok = False
            else:
                ok = repair_capture(path)
        if found.get(OFFLINE) and ok:
            ok = repair_offline(path)
        if not ok:
            failed.append(path.name)
    print("\n== 修复完成 ==" if not failed else f"\n== 没修好：{' '.join(failed)} ==")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\n中断了（正在修的那条，原文件没动）")
