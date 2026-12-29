"""A log can come from a stranger. This decides what it may make the checker open, and how much it may make it unpack.

Opening: a bag names its own files, and only files in the bag's own folder count. A name is judged as text before the system is asked
about it: on Windows, asking whether //host/share/x exists already sends the user's login to that host.
Unpacking: a few kilobytes can unpack to more than any disk holds. The limits are far above what real recorders write; whoever has a
real log above them can unpack it first and check the result.
"""
from __future__ import annotations

import bz2
import io
import os
import re
import shutil
from pathlib import Path

from .mcapio import UnreadableLog
from .older import isjunction

TIMES = 100  # real logs pack to a fifth or so, and to a fiftieth where little happens
PIECE = 1 << 28  # one message or one chunk may always be this big, unpacked; above it, up to TIMES its packed size
WHOLE = 1 << 32  # and all of a log this big
PIECES = 1000  # packed parts, one behind the other, in one chunk
FEW = 2_000_000  # messages; one of them takes about 500 bytes of memory, however small it is in the file
SPARE = 1 << 29  # bytes that unpacking leaves free on the disk
WINDOWS = os.name == "nt"


def too_big(what: str, most: int) -> UnreadableLog:
    return UnreadableLog(f"{what} unpacks to more than {most / (1 << 30):.3g} GB from very little, as no recorder's does. If you trust it, unpack it yourself and check the result")


# ---------------------------------------------------------------- names ----------------------------------------------------------------
def elsewhere(f) -> str:
    """the other computer that a link leads to, or nothing. The link is read, not followed."""
    for _ in range(10):
        if not WINDOWS or not (os.path.islink(f) or isjunction(f)):
            return ""
        to = os.readlink(f)
        if re.match(r"[\\/]{2}(?![?.][\\/][A-Za-z]:)", to):
            return to
        f = os.path.join(os.path.dirname(f), to)
    return ""


def here(f) -> bool:
    """True, or an error for a link to another computer: opening it would send the user's login there"""
    if to := elsewhere(f):
        raise UnreadableLog(f"{Path(f).name} is only a link to another computer ({to}), and wasn't opened")
    return True


def within(folder: Path, name) -> Path | None:
    """the file in this folder that a bag means by a name, or None. Old bags store "bagname/bagname_0.db3", some the full path on the
    robot: then the last part counts."""
    if not isinstance(name, str) or "\0" in name:
        return None
    parts = [x for x in re.split(r"[\\/]" if WINDOWS else "/", name) if x not in ("", ".")]
    fine = lambda x: x != ".." and not (WINDOWS and (":" in x or x[-1] in ". "))  # Windows drops dots and spaces at the end, and x:y is a hidden part of x
    for tail in (parts, parts[-1:]):
        if tail and all(map(fine, tail)):
            at = folder
            if all(here(at := at / x) for x in tail) and at.is_file():
                return at
    return None


def outside(f: Path, folder: Path) -> bool:
    """is it a link to a file that lies somewhere else? Download programs do that, so it is read, and said"""
    return not f.resolve().is_relative_to(folder.resolve())


# ---------------------------------------------------------------- unpacking ----------------------------------------------------------------
def unpacked(kind: str, b: bytes, least: int = 0) -> bytes:
    """one message or chunk. least: how long it should be, if somebody said so"""
    most, whole = max(PIECE, TIMES * len(b)), True
    if kind == "zstd":
        import zstandard

        n = zstandard.frame_content_size(b)
        if n > most:
            raise too_big("a part of this log", most)
        d = zstandard.ZstdDecompressor()
        out = d.decompress(b, max_output_size=max(n, 1)) if n >= 0 else d.stream_reader(b).read(most + 1)  # never more than it says, or than the limit
        whole = len(out) >= max(n, least)
    elif kind == "lz4":
        import lz4.frame

        d = lz4.frame.LZ4FrameDecompressor()
        out = d.decompress(b, max_length=most + 1)
        whole = d.eof
    elif kind == "bz2":
        out, rest, pieces = b"", b, 0
        while rest and len(out) <= most:
            pieces += 1
            if pieces > PIECES:
                raise UnreadableLog(f"a part of this log is made of more than {PIECES:,} packed pieces, as no recorder's is")
            d = bz2.BZ2Decompressor()
            out += d.decompress(rest, most + 1 - len(out))
            whole, rest = d.eof, d.unused_data
    else:
        out = b
    if len(out) > most and kind in ("zstd", "lz4", "bz2"):
        raise too_big("a part of this log", most)
    if not whole:
        raise ValueError("a packed part of it is cut off")
    return out


class Budget:
    """what all parts of one log may unpack to"""

    def __init__(self, size: int, least: int = WHOLE):
        self.most = self.left = max(least, TIMES * size)
        self.messages = max(FEW, size)  # each has its own time, so it takes more than one byte, however well it is packed

    def spend(self, b: bytes, messages: int = 0) -> bytes:
        self.left -= len(b)
        self.messages -= messages
        if self.left < 0:
            raise too_big("this log", self.most)
        if self.messages < 0:
            raise UnreadableLog("this log holds millions of messages in very few bytes, as no recorder's does")
        return b


def _crowded(b: bytes, most: int) -> bool:
    """are there more than so many records in this unpacked chunk? Looked at before the library makes an object of each"""
    at, n = 0, 0
    while at + 9 <= len(b) and n <= most:
        at += 9 + int.from_bytes(b[at + 1 : at + 9], "little")
        n += 1
    return n > most




class _Counted:
    def __init__(self, f, most: int, why: UnreadableLog):
        self.f, self.left, self.why = f, most, why

    def write(self, b) -> int:
        self.left -= len(b)
        if self.left < 0:
            raise self.why
        return self.f.write(b)


def unpack_file(src: Path, dst: Path) -> None:
    import zstandard

    most, room = max(WHOLE, TIMES * src.stat().st_size), shutil.disk_usage(dst.parent).free - SPARE
    why = too_big("this log", most) if most <= room else UnreadableLog("there isn't enough room on the disk to unpack this log")
    with src.open("rb") as fi:
        n = zstandard.frame_content_size(fi.read(18))
        fi.seek(0)
        if n > min(most, room):
            raise why
        with dst.open("wb") as fo:
            zstandard.ZstdDecompressor().copy_stream(fi, _Counted(fo, min(most, room), why))


_chunks: list[Budget] = [Budget(0)]  # what the chunks of the log that is being read may unpack to


def limited_mcap(size: int = 0) -> None:
    """The MCAP package unpacks a chunk to whatever size it has. This puts the limit in between, once. Where it unpacks differs from one version
    of the package to the next (1.7 moved it), so a tiny log is read first: a version that goes past the limit isn't used."""
    from dataclasses import replace

    from mcap import reader, stream_reader

    _chunks[0] = Budget(size)
    if getattr(stream_reader, "limited", False):
        return
    seen = []

    def limit(own):
        def limited(chunk, *a, **k):
            seen.append(1)
            if chunk.compression in ("zstd", "lz4"):
                packed = len(chunk.data)
                chunk = replace(chunk, compression="", data=unpacked(chunk.compression, chunk.data, chunk.uncompressed_size))
                if len(chunk.data) > 31 * _chunks[0].messages and len(chunk.data) > 10 * packed and _crowded(chunk.data, _chunks[0].messages):
                    _chunks[0].spend(b"", _chunks[0].messages + 1)
            _chunks[0].spend(chunk.data)  # an index may name the same chunk again and again
            if chunk.compression == "" and chunk.data.startswith(bytes(9)):
                raise ValueError("damaged: zeros instead of a record")
            return own(chunk, *a, **k)

        return limited

    name = "_get_chunk_data" if hasattr(stream_reader, "_get_chunk_data") else "get_chunk_data_stream"
    if hasattr(stream_reader, name):
        new = limit(getattr(stream_reader, name))
        for module in (stream_reader, reader):  # each may hold its own copy of the name
            if hasattr(module, name):
                setattr(module, name, new)
    for one in (reader.SeekingReader, reader.NonSeekingReader):
        seen.clear()
        if len(list(one(io.BytesIO(_tiny_mcap())).iter_messages())) != 1 or not seen:
            raise UnreadableLog("this version of the mcap package unpacks logs in a way that Quaill Records doesn't know, so a file made to do harm couldn't be stopped. Install another one: pip install \"mcap<1.8\"")
    stream_reader.limited = True


def _tiny_mcap() -> bytes:
    from mcap.writer import CompressionType, Writer

    f = io.BytesIO()
    w = Writer(f, compression=CompressionType.NONE)
    w.start()
    w.add_message(w.register_channel("/x", "json", 0), 1, b"{}", 1)
    w.finish()
    return f.getvalue()


class Sound:
    """A file for the MCAP reader. No record has the number 0: a file full of zeros, as a full disk or a power cut leaves behind, is
    damaged from there on, and would otherwise be stepped through nine bytes at a time."""

    def __init__(self, f):
        self.f = f
        self.seek, self.tell, self.seekable = f.seek, f.tell, f.seekable

    def read(self, n: int = -1) -> bytes:
        b = self.f.read(n)
        if n == 1 and b == b"\0":  # a record's number, or the whole of a message as small as this: then no zeros follow
            after = self.f.read(8)
            self.f.seek(-len(after), 1)
            if after == bytes(8):
                raise ValueError("damaged: zeros instead of a record")
        return b
