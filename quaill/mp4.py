"""How many pictures an MP4 file holds, and how long it runs, from its table of contents. No picture is decoded."""
from __future__ import annotations

import struct

MOST = 64 << 20  # bytes of a table of contents


class NotMp4(ValueError):
    pass


def _boxes(b: bytes, at: int, end: int):
    while at + 8 <= end:
        size, kind = struct.unpack_from(">I4s", b, at)
        head = 8
        if size == 1 and at + 16 <= end:
            size, head = struct.unpack_from(">Q", b, at + 8)[0], 16
        elif size == 0:
            size = end - at
        if size < head or at + size > end:
            raise NotMp4("damaged")
        yield kind, at + head, at + size
        at += size


def _inside(b: bytes, at: int, end: int, *path: bytes):
    """every box at the end of a path of names"""
    for kind, a, e in _boxes(b, at, end):
        if kind == path[0]:
            if len(path) == 1:
                yield a, e
            else:
                yield from _inside(b, a, e, *path[1:])


def contents(f, size: int) -> dict:
    """{"frames", "seconds", "uneven"} of the first picture track. f: something with seek and read. uneven: share of pictures shown for
    a time other than the usual one."""
    at = 0
    while at + 8 <= size:
        f.seek(at)
        h = f.read(16)
        if len(h) < 8:
            break
        n, kind = struct.unpack_from(">I4s", h)
        n = struct.unpack_from(">Q", h, 8)[0] if n == 1 and len(h) == 16 else size - at if n == 0 else n
        if at == 0 and kind != b"ftyp":
            raise NotMp4("not an MP4 file")
        if n < 8:
            raise NotMp4("damaged")
        if kind == b"moov":
            if n > MOST or at + n > size:
                raise NotMp4("cut off" if at + n > size else "damaged")
            f.seek(at)
            return _track(f.read(n))
        at += n
    raise NotMp4("cut off: its table of contents is missing")


def _track(b: bytes) -> dict:
    if any(True for _ in _inside(b, 0, len(b), b"moov", b"mvex")):
        raise NotMp4("written in pieces, so its table of contents has no count")
    try:
        for a, e in _inside(b, 0, len(b), b"moov", b"trak", b"mdia"):
            if not any(b[x + 8 : x + 12] == b"vide" for x, _ in _inside(b, a, e, b"hdlr")):
                continue
            x, _ = next(_inside(b, a, e, b"mdhd"))
            scale = struct.unpack_from(">I", b, x + (20 if b[x] == 1 else 12))[0]
            x, _ = next(_inside(b, a, e, b"minf", b"stbl", b"stsz"))
            frames = struct.unpack_from(">I", b, x + 8)[0]
            x, y = next(_inside(b, a, e, b"minf", b"stbl", b"stts"))
            k = struct.unpack_from(">I", b, x + 4)[0]
            if x + 8 + 8 * k > y:
                raise NotMp4("damaged")
            times: dict[int, int] = {}
            for i in range(k):
                many, long = struct.unpack_from(">II", b, x + 8 + 8 * i)
                times[long] = times.get(long, 0) + many
            if not scale or sum(times.values()) != frames:
                raise NotMp4("damaged")
            usual = max(times, key=times.get, default=0)
            # clocks that can't divide a second evenly write 33, 33, 34: that is the usual time too
            return {"frames": frames, "seconds": sum(t * m for t, m in times.items()) / scale, "uneven": sum(m for t, m in times.items() if abs(t - usual) > 1 + usual // 10) / frames if frames else 0.0}
    except (struct.error, StopIteration, IndexError):
        raise NotMp4("damaged") from None
    raise NotMp4("holds no picture track")
