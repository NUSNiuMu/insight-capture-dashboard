"""Helpers for calling into the vendor's native libraries."""

from __future__ import annotations

import contextlib
import ctypes
import os
import sys


@contextlib.contextmanager
def suppress_native_stdout():
    """Silence output the vendor C libraries write straight to file descriptor 1.

    ``libMarvinSDK.so``/``libKine.so`` print frame dumps and planning logs from C code
    directly to fd 1 on many calls. ``contextlib.redirect_stdout`` cannot intercept that,
    and left alone it corrupts any in-place terminal display. This temporarily points
    fd 1 at /dev/null, flushing both the C and Python buffers on the way out.
    """
    sys.stdout.flush()
    saved_fd = os.dup(1)
    devnull_fd = os.open(os.devnull, os.O_WRONLY)
    try:
        os.dup2(devnull_fd, 1)
        yield
    finally:
        with contextlib.suppress(Exception):
            ctypes.CDLL(None).fflush(None)
        sys.stdout.flush()
        os.dup2(saved_fd, 1)
        os.close(devnull_fd)
        os.close(saved_fd)
