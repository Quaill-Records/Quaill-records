"""What Python 3.10 and 3.11 don't have yet. Robots on Ubuntu 22.04 (ROS 2 Humble) come with 3.10."""
from __future__ import annotations

import hashlib
import math
import operator
import os
import stat

try:
    sumprod = math.sumprod
except AttributeError:

    def sumprod(a, b) -> float:
        return math.fsum(map(operator.mul, a, b))


def digest(f) -> bytes:
    """SHA-256 of an open file"""
    h = hashlib.sha256()
    while b := f.read(1 << 20):
        h.update(b)
    return h.digest()


def isjunction(path) -> bool:
    """a folder on Windows that only points to another one"""
    try:
        return getattr(os.lstat(path), "st_reparse_tag", 0) == getattr(stat, "IO_REPARSE_TAG_MOUNT_POINT", -1)
    except (OSError, ValueError):
        return False
