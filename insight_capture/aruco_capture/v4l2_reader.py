"""One UVC camera's MJPEG frames, passed through untouched and stamped with
their V4L2 kernel capture time.

Runs as a child process: sources.py's usb_worker starts it on the capture host,
edge_agent.py starts it on the RDK X5 board (both by file path, so nothing but
the standard library is imported):

    python3 v4l2_reader.py DEVICE WIDTH HEIGHT FPS [--manual-exposure [--exposure N] | --auto-exposure]

WIDTH / HEIGHT / FPS of 0 keep the camera's current setting; FPS is set on the
camera itself (VIDIOC_S_PARM, the driver picks its nearest frame interval).
A camera that then runs faster than FPS has frames dropped here, evenly, so
FPS is what comes out (frame_gate): the DECXIN fisheyes offer only 60 fps at
1280x720 MJPEG, and asked for 30 they deliver every other frame.
For every frame stdout carries HEADER (stamp_ns, size) followed by `size` bytes
of JPEG. stamp_ns is the V4L2 buffer timestamp, CLOCK_MONOTONIC like the
parent's time.monotonic_ns(), so it doubles as the frame's sample time.

The camera's own JPEG goes out as is (no decode / re-encode); frames the
driver flags as broken, or without JPEG start / end markers, are skipped.
Errors end the process with one line on stderr, which the parent shows on the
page. A driver stall is the parent's to handle: it kills this process after
4 s without a frame.
"""

import argparse
import ctypes
import errno
import fcntl
import mmap
import os
import select
import struct
import sys
import time

# Per frame on stdout: kernel capture time (ns, CLOCK_MONOTONIC), JPEG size.
HEADER = struct.Struct("<qI")


def command_args(item):
    """Arguments after the device path for one capture.json "rgb" item."""
    args = [str(int(item.get("width", 0))), str(int(item.get("height", 0))), str(item.get("fps", 0))]
    if item.get("auto_exposure") is False:
        args.append("--manual-exposure")
        if "exposure_time_absolute" in item:
            args += ["--exposure", str(int(item["exposure_time_absolute"]))]
    elif item.get("auto_exposure") is True:
        # Explicitly back to automatic: a UVC camera keeps the mode it was
        # last set to across opens, so leaving the controls alone would keep
        # a manual exposure set earlier.
        args.append("--auto-exposure")
    return args


# ---- linux/videodev2.h. Sizes and ioctl numbers match the kernel headers on
# 64-bit Linux (x86_64 and aarch64): capability 104, format 208,
# streamparm 204, requestbuffers 20, buffer 88, control 8.
class _Capability(ctypes.Structure):
    _fields_ = [
        ("driver", ctypes.c_char * 16),
        ("card", ctypes.c_char * 32),
        ("bus_info", ctypes.c_char * 32),
        ("version", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("device_caps", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 3),
    ]


class _PixFormat(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("sizeimage", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("priv", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("ycbcr_enc", ctypes.c_uint32),
        ("quantization", ctypes.c_uint32),
        ("xfer_func", ctypes.c_uint32),
    ]


class _FormatUnion(ctypes.Union):
    # The pointer member gives the union the alignment struct v4l2_window's
    # pointers give it in the kernel header (8 on 64-bit).
    _fields_ = [("pix", _PixFormat), ("raw_data", ctypes.c_uint8 * 200), ("_align", ctypes.c_void_p)]


class _Format(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("fmt", _FormatUnion)]


class _Fract(ctypes.Structure):
    _fields_ = [("numerator", ctypes.c_uint32), ("denominator", ctypes.c_uint32)]


class _CaptureParm(ctypes.Structure):
    _fields_ = [
        ("capability", ctypes.c_uint32),
        ("capturemode", ctypes.c_uint32),
        ("timeperframe", _Fract),
        ("extendedmode", ctypes.c_uint32),
        ("readbuffers", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 4),
    ]


class _ParmUnion(ctypes.Union):
    _fields_ = [("capture", _CaptureParm), ("raw_data", ctypes.c_uint8 * 200)]


class _StreamParm(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("parm", _ParmUnion)]


class _RequestBuffers(ctypes.Structure):
    _fields_ = [
        ("count", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("flags", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class _TimeVal(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_long), ("tv_usec", ctypes.c_long)]


class _TimeCode(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("frames", ctypes.c_uint8),
        ("seconds", ctypes.c_uint8),
        ("minutes", ctypes.c_uint8),
        ("hours", ctypes.c_uint8),
        ("userbits", ctypes.c_uint8 * 4),
    ]


class _BufferM(ctypes.Union):
    _fields_ = [
        ("offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("planes", ctypes.c_void_p),
        ("fd", ctypes.c_int32),
    ]


class _Buffer(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("timestamp", _TimeVal),
        ("timecode", _TimeCode),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("m", _BufferM),
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
    ]


class _Control(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32), ("value", ctypes.c_int32)]


def _ioc(direction, number, size):
    return (direction << 30) | (size << 16) | (ord("V") << 8) | number


VIDIOC_QUERYCAP = _ioc(2, 0, ctypes.sizeof(_Capability))
VIDIOC_G_FMT = _ioc(3, 4, ctypes.sizeof(_Format))
VIDIOC_S_FMT = _ioc(3, 5, ctypes.sizeof(_Format))
VIDIOC_REQBUFS = _ioc(3, 8, ctypes.sizeof(_RequestBuffers))
VIDIOC_QUERYBUF = _ioc(3, 9, ctypes.sizeof(_Buffer))
VIDIOC_QBUF = _ioc(3, 15, ctypes.sizeof(_Buffer))
VIDIOC_DQBUF = _ioc(3, 17, ctypes.sizeof(_Buffer))
VIDIOC_STREAMON = _ioc(1, 18, ctypes.sizeof(ctypes.c_int))
VIDIOC_STREAMOFF = _ioc(1, 19, ctypes.sizeof(ctypes.c_int))
VIDIOC_G_PARM = _ioc(3, 21, ctypes.sizeof(_StreamParm))
VIDIOC_S_PARM = _ioc(3, 22, ctypes.sizeof(_StreamParm))
VIDIOC_S_CTRL = _ioc(3, 28, ctypes.sizeof(_Control))

BUF_TYPE_VIDEO_CAPTURE = 1
MEMORY_MMAP = 1
PIX_FMT_MJPEG = 0x47504A4D  # "MJPG"
CAP_VIDEO_CAPTURE = 0x00000001
CAP_STREAMING = 0x04000000
CAP_DEVICE_CAPS = 0x80000000
CAP_TIMEPERFRAME = 0x1000
BUF_FLAG_ERROR = 0x40
BUF_FLAG_TIMESTAMP_MASK = 0xE000
BUF_FLAG_TIMESTAMP_MONOTONIC = 0x2000
CID_EXPOSURE_AUTO = 0x009A0901  # auto_exposure; 1 = manual, 3 = aperture priority (UVC's automatic)
CID_EXPOSURE_ABSOLUTE = 0x009A0902  # exposure_time_absolute
CID_EXPOSURE_AUTO_PRIORITY = 0x009A0903  # exposure_dynamic_framerate

BUFFERS = 4

# What the page shows for the errors a camera typically ends with.
REASONS = {
    errno.ENOENT: "相机未连接",
    errno.ENODEV: "相机已断开",
    errno.EBUSY: "相机被其他程序占用",
    errno.EACCES: "没有相机访问权限（运行用户需在 video 组）",
    errno.EPERM: "没有相机访问权限（运行用户需在 video 组）",
    errno.ENOSPC: "USB 带宽不足，请降低分辨率 / 帧率，或检查 uvcvideo 的 limitsize 设置",
    errno.EPROTO: "相机 USB 通信出错",
    errno.EIO: "相机读取出错",
}


class ReaderError(Exception):
    pass


def _ioctl(fd, request, value, what):
    try:
        fcntl.ioctl(fd, request, value)
    except OSError as exc:
        reason = REASONS.get(exc.errno)
        raise ReaderError(f"{reason or what}（{exc.strerror}）") from exc


def _set_control(fd, cid, value):
    """Best effort: a camera without the control keeps its default."""
    try:
        fcntl.ioctl(fd, VIDIOC_S_CTRL, _Control(cid, value))
        return True
    except OSError:
        return False


def _jpeg(frame):
    """The JPEG in a driver buffer: must start with SOI; anything after the
    last EOI (padding some cameras send) is cut off. None if broken."""
    if frame[:2] != b"\xff\xd8":
        return None
    end = frame.rfind(b"\xff\xd9")
    if end < 2:
        return None
    return frame if end + 2 == len(frame) else frame[: end + 2]


def _write_all(fd, data):
    view = memoryview(data)
    while view:
        view = view[os.write(fd, view) :]


def apply_exposure(fd, manual_exposure, exposure, auto_exposure=False):
    """Exposure controls, each on its own so a camera lacking one still gets
    the others. exposure_dynamic_framerate=0 either way: otherwise the camera
    may stretch frame intervals to fit the exposure. exposure_time_absolute
    is in 0.1 ms (156 = 15.6 ms)."""
    if manual_exposure:
        _set_control(fd, CID_EXPOSURE_AUTO_PRIORITY, 0)
        _set_control(fd, CID_EXPOSURE_AUTO, 1)
        if exposure is not None:
            _set_control(fd, CID_EXPOSURE_ABSOLUTE, exposure)
    elif auto_exposure:
        _set_control(fd, CID_EXPOSURE_AUTO_PRIORITY, 0)
        if not _set_control(fd, CID_EXPOSURE_AUTO, 3):
            _set_control(fd, CID_EXPOSURE_AUTO, 0)


def open_camera(device, width, height, fps, manual_exposure, exposure, auto_exposure=False):
    """Open, configure and start streaming. Returns (fd, mmaps, format)."""
    try:
        fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    except OSError as exc:
        raise ReaderError(f"{REASONS.get(exc.errno, '无法打开相机')}（{exc.strerror}）") from exc
    try:
        cap = _Capability()
        _ioctl(fd, VIDIOC_QUERYCAP, cap, "不是 V4L2 设备")
        bits = cap.device_caps if cap.capabilities & CAP_DEVICE_CAPS else cap.capabilities
        if not bits & CAP_VIDEO_CAPTURE or not bits & CAP_STREAMING:
            raise ReaderError("该节点不是视频采集节点（请选 video-index0）")

        fmt = _Format(type=BUF_TYPE_VIDEO_CAPTURE)
        _ioctl(fd, VIDIOC_G_FMT, fmt, "读取相机格式失败")
        if width and height:
            fmt.fmt.pix.width, fmt.fmt.pix.height = width, height
        fmt.fmt.pix.pixelformat = PIX_FMT_MJPEG
        fmt.fmt.pix.field = 0  # V4L2_FIELD_ANY
        _ioctl(fd, VIDIOC_S_FMT, fmt, "设置相机格式失败")
        if fmt.fmt.pix.pixelformat != PIX_FMT_MJPEG:
            raise ReaderError("相机不支持 MJPEG 输出")

        actual = None  # the frame rate the driver settled on
        if fps and fps > 0:
            parm = _StreamParm(type=BUF_TYPE_VIDEO_CAPTURE)
            _ioctl(fd, VIDIOC_G_PARM, parm, "读取相机帧率失败")
            if parm.parm.capture.capability & CAP_TIMEPERFRAME:
                parm.parm.capture.timeperframe.numerator = 1000
                parm.parm.capture.timeperframe.denominator = int(round(fps * 1000))
                _ioctl(fd, VIDIOC_S_PARM, parm, "设置相机帧率失败")  # writes back what it set
            interval = parm.parm.capture.timeperframe
            if interval.numerator and interval.denominator:
                actual = interval.denominator / interval.numerator

        apply_exposure(fd, manual_exposure, exposure, auto_exposure)

        request = _RequestBuffers(count=BUFFERS, type=BUF_TYPE_VIDEO_CAPTURE, memory=MEMORY_MMAP)
        _ioctl(fd, VIDIOC_REQBUFS, request, "申请相机缓冲区失败")
        if request.count < 2:
            raise ReaderError("相机缓冲区不足")
        maps = []
        for index in range(request.count):
            buffer = _Buffer(index=index, type=BUF_TYPE_VIDEO_CAPTURE, memory=MEMORY_MMAP)
            _ioctl(fd, VIDIOC_QUERYBUF, buffer, "查询相机缓冲区失败")
            maps.append(
                mmap.mmap(fd, buffer.length, mmap.MAP_SHARED, mmap.PROT_READ, offset=buffer.m.offset)
            )
            _ioctl(fd, VIDIOC_QBUF, buffer, "相机缓冲区入队失败")
        _ioctl(fd, VIDIOC_STREAMON, struct.pack("i", BUF_TYPE_VIDEO_CAPTURE), "相机开始采集失败")
        return fd, maps, fmt.fmt.pix, actual
    except BaseException:
        os.close(fd)
        raise


def frame_gate(fps, actual):
    """Least spacing (ns) between frames passed on, or 0 for every frame.

    Only when the camera runs over 1.25x the rate asked for. 3/4 of the asked
    interval keeps the pick even and tolerates jitter: 60 fps frames 16.7 ms
    apart, 30 asked (33.3 ms, gate 25 ms): kept at 0, skipped at 16.7 (< 25),
    kept at 33.3, skipped at 50, ... every other frame, 33.3 ms apart."""
    if not fps or fps <= 0 or not actual or actual <= fps * 1.25:
        return 0
    return int(0.75e9 / fps)


def stream(fd, maps, out, gate_ns=0):
    """Forward frames to `out` (a file descriptor) until an error; with
    gate_ns, only frames at least that long after the last one forwarded."""
    last = None
    while True:
        if not select.select([fd], [], [], 2.0)[0]:
            continue  # the parent restarts us after 4 s without a frame
        buffer = _Buffer(type=BUF_TYPE_VIDEO_CAPTURE, memory=MEMORY_MMAP)
        try:
            fcntl.ioctl(fd, VIDIOC_DQBUF, buffer)
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EINTR):
                continue
            raise ReaderError(f"{REASONS.get(exc.errno, '相机读取出错')}（{exc.strerror}）") from exc
        now = time.monotonic_ns()
        try:
            broken = buffer.flags & BUF_FLAG_ERROR or buffer.bytesused < 4
            frame = None if broken else maps[buffer.index][: buffer.bytesused]
        finally:
            # Back to the driver before writing, so it always has buffers.
            _ioctl(fd, VIDIOC_QBUF, buffer, "相机缓冲区入队失败")
        jpeg = None if frame is None else _jpeg(frame)
        if jpeg is None:
            continue
        stamp = now
        if buffer.flags & BUF_FLAG_TIMESTAMP_MASK == BUF_FLAG_TIMESTAMP_MONOTONIC:
            kernel = buffer.timestamp.tv_sec * 1_000_000_000 + buffer.timestamp.tv_usec * 1000
            # A frame waits at most a few buffers in the driver; anything far
            # off is not a CLOCK_MONOTONIC stamp after all.
            if now - 2_000_000_000 < kernel <= now + 1_000_000:
                stamp = kernel
        if gate_ns and last is not None and stamp - last < gate_ns:
            continue
        last = stamp
        _write_all(out, HEADER.pack(stamp, len(jpeg)) + jpeg)


def main(argv=None):
    parser = argparse.ArgumentParser(description="V4L2 MJPEG 直通读取（内核时间戳）")
    parser.add_argument("device")
    parser.add_argument("width", type=int)
    parser.add_argument("height", type=int)
    parser.add_argument("fps", type=float)
    parser.add_argument("--manual-exposure", action="store_true", help="关闭自动曝光")
    parser.add_argument("--exposure", type=int, help="手动曝光时间（exposure_time_absolute，单位 0.1 ms）")
    parser.add_argument("--auto-exposure", action="store_true", help="恢复相机自动曝光")
    args = parser.parse_args(argv)
    fd = None
    try:
        fd, maps, _, actual = open_camera(
            args.device, args.width, args.height, args.fps, args.manual_exposure, args.exposure,
            args.auto_exposure,
        )
        stream(fd, maps, sys.stdout.fileno(), frame_gate(args.fps, actual))
    except ReaderError as exc:
        print(exc, file=sys.stderr, flush=True)
        return 1
    except (BrokenPipeError, KeyboardInterrupt):
        return 0  # the parent went away or stopped us
    finally:
        if fd is not None:
            try:
                fcntl.ioctl(fd, VIDIOC_STREAMOFF, struct.pack("i", BUF_TYPE_VIDEO_CAPTURE))
            except OSError:
                pass
            os.close(fd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
