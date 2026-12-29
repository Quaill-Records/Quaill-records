"""Robot datasets in Zarr stores, version 2 and 3, as a folder or a .zarr.zip: the replay buffers of Diffusion Policy, UMI and others.

  data/action, data/state (or joint positions, or robot0_eef_pos ... of a hand-held gripper), meta/episode_ends
  or one group per episode with an action array in it

Only the arrays that are needed are unpacked, never the pictures. zstd and lz4 come from the packages Quaill Records already has; Blosc's own
wrapping (blocks, split streams, byte and bit shuffle) is undone here.
"""
from __future__ import annotations

import bz2
import hashlib
import json
import lzma
import math
import os
import re
import struct
import sys
import zipfile
import zlib
from array import array
from pathlib import Path

from .gather import FLAG, MOST_VALUES, NOT_POSITION, RATE, STATE, WIDEST, Unreadable, _natural, file_digest, gather, is_joints, joined, rows
from .limits import here

MOST_BYTES = 1 << 28  # one array, unpacked
MOST_META = 4_000_000
MOST_CHUNKS = 200_000
MOST_ARRAYS = 20_000
DEEPEST = 8
TYPES = {"b1": ("B", 1), "u1": ("B", 1), "i1": ("b", 1), "u2": ("H", 2), "i2": ("h", 2), "u4": ("I", 4), "i4": ("i", 4), "u8": ("Q", 8), "i8": ("q", 8), "f2": ("e", 2), "f4": ("f", 4), "f8": ("d", 8)}
V3 = {"bool": "b1", "uint8": "u1", "int8": "i1", "uint16": "u2", "int16": "i2", "uint32": "u4", "int32": "i4", "uint64": "u8", "int64": "i8", "float16": "f2", "float32": "f4", "float64": "f8"}
HAND = re.compile(r"^(?P<who>.*?)(eef|ee|tcp)_(pos|rot_axis_angle|rot|quat|pose)$", re.I)
WIDTH = re.compile(r"gripper_width$", re.I)
NOT_MEASURED = re.compile(r"start|goal|target|wrt|demo_|command|action|desired", re.I)
CLOCK = re.compile(r"^(robot0_)?(timestamps?|time)$", re.I)


# ---------------------------------------------------------------- unpacking ----------------------------------------------------------------
def _zstd(b: bytes, most: int) -> bytes:
    import zstandard

    n = zstandard.frame_content_size(b)
    if n > most:
        raise Unreadable("damaged")
    return zstandard.ZstdDecompressor().decompress(b, max_output_size=most) if n != 0 else b""


def _lz4(b: bytes, most: int) -> bytes:
    import lz4.block

    return lz4.block.decompress(b, uncompressed_size=most)


def _lz4_sized(b: bytes, most: int) -> bytes:
    n = int.from_bytes(b[:4], "little")
    if n > most:
        raise Unreadable("damaged")
    return _lz4(b[4:], n)


def _inflate(b: bytes, most: int) -> bytes:
    return _whole(zlib.decompressobj(47), b, most)  # zlib or gzip


def _whole(d, b: bytes, most: int) -> bytes:
    out = d.decompress(b, most + 1)
    if len(out) > most or not d.eof:
        raise Unreadable("damaged")
    return out


_SPREAD = [bytes(b >> i & 1 for i in range(8)) for b in range(256)]


def _unshuffle(b: bytes, size: int) -> bytes:
    n = len(b) // size
    out = bytearray(b)  # what doesn't fill a whole number stays at the end
    for j in range(size):
        out[j : n * size : size] = b[j * n : (j + 1) * n]
    return bytes(out)


def _bitunshuffle(b: bytes, size: int) -> bytes:
    n = len(b) // size
    if n % 8:  # c-blosc 1 then leaves the whole block as it was (shuffle.c)
        return b
    out = bytearray(b)
    for j in range(size):
        v = 0
        for bit in range(8):
            at = (j * 8 + bit) * (n // 8)
            v |= int.from_bytes(b"".join([_SPREAD[x] for x in b[at : at + n // 8]]), "little") << bit
        out[j : n * size : size] = v.to_bytes(n, "little")
    return bytes(out)


def blosc(b: bytes, most: int) -> bytes:
    """a Blosc 1 frame"""
    if len(b) < 16:
        raise Unreadable("damaged")
    version, _, flags, size = b[:4]
    total, block, packed = struct.unpack_from("<3I", b, 4)
    if version > 2:
        raise Unreadable("packed with Blosc 2, can't be read")
    if total > most or packed > len(b) or not size:
        raise Unreadable("damaged")
    if not total:
        return b""
    if flags & 2:  # stored as it is
        if len(b) < 16 + total:
            raise Unreadable("damaged")
        return b[16 : 16 + total]
    inner = {1: _lz4, 3: _inflate, 4: _zstd}.get(flags >> 5)
    if not inner:
        raise Unreadable(f"packed with Blosc's {({0: 'blosclz', 2: 'snappy'}).get(flags >> 5, 'unknown method')}, can't be read")
    if not 0 < block <= total:
        raise Unreadable("damaged")
    count = -(-total // block)
    if 16 + 4 * count > packed:
        raise Unreadable("damaged")
    out = []
    for i, at in enumerate(struct.unpack_from(f"<{count}I", b, 16)):
        want = min(block, total - i * block)
        parts = size if not flags & 16 and size <= 16 and block // size >= 128 and want == block else 1
        each, got = want // parts, []
        for _ in range(parts):
            if at + 4 > packed:
                raise Unreadable("damaged")
            (n,) = struct.unpack_from("<i", b, at)
            if n <= 0 or at + 4 + n > packed:
                raise Unreadable("damaged")
            x = b[at + 4 : at + 4 + n]
            x = x if n == each else inner(x, each)
            if len(x) != each:
                raise Unreadable("damaged")
            got.append(x)
            at += 4 + n
        x = b"".join(got)
        if len(x) != want:
            raise Unreadable("damaged")
        if flags & 1 and size > 1:
            x = _unshuffle(x, size)
        elif flags & 4 and want >= size:
            x = _bitunshuffle(x, size)
        out.append(x)
    return b"".join(out)


UNPACK = {
    "blosc": blosc, "zstd": _zstd, "lz4": _lz4_sized, "zlib": _inflate, "gzip": _inflate,
    "bz2": lambda b, most: _whole(bz2.BZ2Decompressor(), b, most), "lzma": lambda b, most: _whole(lzma.LZMADecompressor(memlimit=1 << 28), b, most),
    "crc32c": lambda b, most: b[:-4],
}


# ---------------------------------------------------------------- the store ----------------------------------------------------------------
class Folder:
    def __init__(self, path: Path):
        self.path, self.sha = path, hashlib.sha256()

    def names(self, group: str) -> list[str]:
        with os.scandir(self.path / group if group else self.path) as it:
            out = [e.name for e in it if e.is_dir(follow_symlinks=False)]
        if len(out) > MOST_ARRAYS:
            raise Unreadable("too many arrays")
        return sorted(out, key=_natural)

    def get(self, name: str, most: int) -> bytes | None:
        f = self.path / name
        if not f.is_file():
            return None
        if f.stat().st_size > most:
            raise Unreadable(f"{name}: too big")
        b = f.read_bytes()
        self.sha.update(name.encode() + b"\0" + hashlib.sha256(b).digest())
        return b

    def close(self):
        pass


class Zip:
    def __init__(self, path: Path):
        self.zip = zipfile.ZipFile(path)
        self.children: dict[str, set[str]] = {}
        self.info = {}
        for i in self.zip.infolist():
            name = i.filename.replace("\\", "/").strip("/")
            if not i.is_dir():
                self.info[name] = i
            if name.count("/") > 2 * DEEPEST + 8:  # nothing is looked for that deep, and each folder above it would take memory
                continue
            group, _, last = name.rpartition("/")
            if last in (".zarray", ".zgroup", "zarr.json"):  # only these say that something is there; chunks can be a million
                while group:
                    above, _, own = group.rpartition("/")
                    if own in self.children.setdefault(above, set()):
                        break
                    self.children[above].add(own)
                    group = above

    def names(self, group: str) -> list[str]:
        out = self.children.get(group, ())
        if len(out) > MOST_ARRAYS:
            raise Unreadable("too many arrays")
        return sorted(out, key=_natural)

    def get(self, name: str, most: int) -> bytes | None:
        i = self.info.get(name)
        if i is None:
            return None
        if i.file_size > most:
            raise Unreadable(f"{name}: too big")
        with self.zip.open(i) as f:
            b = f.read(most + 1)
        if len(b) > most:
            raise Unreadable(f"{name}: damaged")
        return b

    def close(self):
        self.zip.close()


class Array:
    """what an array's description says, checked"""

    def __init__(self, store, path: str):
        self.store, self.path = store, path
        b = store.get(f"{path}/.zarray", MOST_META)
        if b is not None:
            self._v2(json.loads(b))
        else:
            b = store.get(f"{path}/zarr.json", MOST_META)
            j = json.loads(b) if b else {}
            if j.get("node_type") != "array":
                raise LookupError
            self._v3(j)
        if len(self.shape) != len(self.chunks) or not all(type(x) is int and x >= 0 for x in self.shape) or not all(type(x) is int and x > 0 for x in self.chunks):
            raise Unreadable(f"{path}: damaged")

    def _v2(self, j):
        t = j["dtype"]
        self.shape, self.chunks = tuple(j["shape"]), tuple(j["chunks"])
        self.type, self.big = (t[1:], t[0] == ">") if isinstance(t, str) else (None, False)
        self.flip = j.get("order") == "F"
        self.key = lambda c, sep=("/" if j.get("dimension_separator") == "/" else "."): sep.join(map(str, c)) or "0"
        filters = [str(f.get("id")) for f in j.get("filters") or []]
        comp = j.get("compressor")
        self.codecs = [str(comp.get("id"))] if comp else []
        self.problem = f"uses the filter {filters[0][:30]}" if filters else ""
        self.shard = None

    def _v3(self, j):
        t = j.get("data_type")
        self.shape = tuple(j["shape"])
        grid = j["chunk_grid"]
        even = grid.get("name") == "regular"
        self.chunks = tuple(grid["configuration"]["chunk_shape"]) if even else (1,) * len(self.shape)
        self.type = V3.get(t) if isinstance(t, str) else None
        enc = j.get("chunk_key_encoding") or {}
        old = enc.get("name") == "v2"
        sep = str((enc.get("configuration") or {}).get("separator") or ("." if old else "/"))[:1]
        self.key = lambda c: (sep.join(map(str, c)) or "0") if old else sep.join(["c", *map(str, c)])
        self.problem, self.shard = "" if even else "has uneven chunks", None
        codecs = j.get("codecs") or []
        if len(codecs) == 1 and codecs[0].get("name") == "sharding_indexed":
            c = codecs[0]["configuration"]
            inner = tuple(c["chunk_shape"])
            index = [x.get("name") for x in c.get("index_codecs") or [{"name": "bytes"}, {"name": "crc32c"}]]
            if len(inner) != len(self.chunks) or any(type(i) is not int or i < 1 or o % i for i, o in zip(inner, self.chunks)) or set(index) - {"bytes", "crc32c"}:
                raise Unreadable(f"{self.path}: damaged")
            self.shard = (inner, 4 if "crc32c" in index else 0, c.get("index_location") == "start")
            codecs = c.get("codecs") or []
        self.codecs, self.flip, self.big = [], False, False
        for x in codecs:
            name, conf = str(x.get("name")), x.get("configuration") or {}
            if name == "bytes":
                self.big = conf.get("endian") == "big"
            elif name == "transpose" and not self.codecs:
                order = conf.get("order")
                if order in ("F", list(range(len(self.shape)))[::-1]):
                    self.flip = not self.flip
                elif order not in ("C", list(range(len(self.shape)))):
                    self.problem = "uses an unusual order"
            else:
                self.codecs.append(name)

    @property
    def table(self) -> bool:
        return self.type in TYPES and (len(self.shape) == 1 or len(self.shape) == 2 and 1 <= self.shape[1] <= WIDEST)

    def _unpacked(self, b: bytes, shape) -> array | list:
        letter, size = TYPES[self.type]
        want = math.prod(shape) * size
        for k, name in enumerate(reversed(self.codecs)):
            b = UNPACK[name](b, want + (4 * len(self.codecs) if k < len(self.codecs) - 1 else 0) + (64 if name == "crc32c" else 0))
        if len(b) != want:
            raise Unreadable(f"{self.path}: damaged")
        if letter == "e":
            v = list(struct.unpack(f"{'>' if self.big else '<'}{want // 2}e", b))
        else:
            v = array(letter)
            v.frombytes(b)
            if size > 1 and self.big != (sys.byteorder == "big"):
                v.byteswap()
        if self.flip and len(shape) == 2:
            v = [x for r in range(shape[0]) for x in v[r :: shape[0]]]
        return v

    def values(self) -> list[tuple]:
        """rows of numbers; a 1-D array gives rows of one"""
        if self.type not in TYPES:
            raise Unreadable(f"{self.path}: numbers of an unknown kind")
        if self.problem or (bad := next((c for c in self.codecs if c not in UNPACK), "")):
            raise Unreadable(f"{self.path}: {self.problem or 'packed with ' + bad[:30]}, can't be read")
        n, wide = self.shape[0], self.shape[1] if len(self.shape) == 2 else 1
        tall, across = self.chunks[0], self.chunks[1] if len(self.chunks) == 2 else 1
        size = TYPES[self.type][1]
        if max(n * wide, tall * across) > MOST_VALUES or n * wide * size > MOST_BYTES or tall * across * size * (-(-n // tall) * -(-wide // across)) > max(2 * MOST_BYTES, 2 * n * wide * size) or tall * across * size > MOST_BYTES or -(-n // tall) * -(-wide // across) > MOST_CHUNKS:
            raise Unreadable(f"{self.path}: too big")
        if self.shard:
            parts = [self._shard(c, (n, wide)) for c in self._grid(n, wide, tall, across)]
            pieces, (tall, across) = {k: v for p in parts for k, v in p.items()}, (self.shard[0] + (1,))[:2]
        else:
            pieces = {}
            for c in self._grid(n, wide, tall, across):
                b = self.store.get(f"{self.path}/{self.key(c[: len(self.shape)])}", MOST_BYTES + 1_000_000)
                if b is None:
                    raise Unreadable(f"{self.path}: a piece is missing")  # Zarr would fill it up with zeros; that would be made-up data
                pieces[c] = self._unpacked(b, (tall, across))
        out: list[tuple] = []
        for i in range(-(-n // tall)):
            side = [rows(pieces[i, k], across) for k in range(-(-wide // across))]
            out += joined(side) if len(side) > 1 else side[0]
        del out[n:]
        return out if (-(-wide // across)) * across == wide else [r[:wide] for r in out]

    def _grid(self, n, wide, tall, across):
        return [(i, k) for i in range(-(-n // tall)) for k in range(-(-wide // across))]

    def _shard(self, c, full) -> dict:
        inner, crc, first = self.shard
        inner2, outer2 = (inner + (1,))[:2], (self.chunks + (1,))[:2]
        grid = [o // i for i, o in zip(inner2, outer2)]
        count = grid[0] * grid[1]
        if count > MOST_CHUNKS:
            raise Unreadable(f"{self.path}: too big")
        b = self.store.get(f"{self.path}/{self.key(c[: len(self.shape)])}", MOST_BYTES + 1_000_000)
        if b is None:
            raise Unreadable(f"{self.path}: a piece is missing")
        size = 16 * count
        if len(b) < size + crc:
            raise Unreadable(f"{self.path}: damaged")
        index = struct.unpack_from(f"<{2 * count}Q", b, 0 if first else len(b) - size - crc)
        out = {}
        for m in range(count):
            i, k = c[0] * grid[0] + m // grid[1], c[1] * grid[1] + m % grid[1]
            if i * inner2[0] >= full[0] or k * inner2[1] >= full[1]:
                continue
            at, length = index[2 * m], index[2 * m + 1]
            if at == length == (1 << 64) - 1:
                raise Unreadable(f"{self.path}: a piece is missing")
            if at + length > len(b):
                raise Unreadable(f"{self.path}: damaged")
            out[i, k] = self._unpacked(b[at : at + length], inner2)
        return out


def _array(store, path: str) -> Array | None:
    try:
        return Array(store, path)
    except LookupError:
        return None


# ---------------------------------------------------------------- the episodes ----------------------------------------------------------------
def _attrs(store, group: str) -> dict:
    at = f"{group}/" if group else ""
    for name in (".zattrs", "zarr.json"):
        try:
            j = json.loads(store.get(at + name, MOST_META) or b"{}")
        except ValueError:
            continue
        j = j.get("attributes") if name == "zarr.json" and isinstance(j, dict) else j
        if isinstance(j, dict) and j:
            return j
    return {}


def _is_array(store, path: str) -> bool:
    return store.get(f"{path}/.zarray", MOST_META) is not None or b'"array"' in (store.get(f"{path}/zarr.json", MOST_META) or b"")


def _roots(store, group="", depth=0):
    """groups that hold a replay buffer, or an episode of their own"""
    names = store.names(group)
    at = f"{group}/" if group else ""
    if "data" in names and "meta" in names and _array(store, f"{at}meta/episode_ends"):
        yield group, True
        return
    if any(k in names for k in ("action", "actions")) and _array(store, at + ("action" if "action" in names else "actions")):
        yield group, False
        return
    if depth < DEEPEST:
        for k in names:
            if not _is_array(store, at + k):
                yield from _roots(store, at + k, depth + 1)


def _tables(store, group: str, length: int | None = None, depth=0) -> dict[str, Array]:
    out = {}
    for k in store.names(group):
        path = f"{group}/{k}" if group else k
        a = _array(store, path)
        if a is None:
            if depth < 3 and not NOT_POSITION.search(k):
                out.update({f"{k}/{x}": y for x, y in _tables(store, path, length, depth + 1).items()})
        elif a.table and (length is None or a.shape[0] == length):
            out[k] = a
    return out


def _columns(t: dict[str, Array]) -> tuple[list[str], list[str], bool]:
    """(commands, measured positions, are the commands missing?)"""
    act = [k for k in ("action", "actions") if k in t][:1]
    joints = [k for k in t if is_joints(k)]
    depth = min((k.count("/") for k in joints), default=0)
    pos = [k for k in joints if k.count("/") == depth]
    hand = [k for k in t if (HAND.match(k.split("/")[-1]) or WIDTH.search(k)) and not NOT_MEASURED.search(k)]
    pos = pos or [k for k in t if STATE.search(k.split("/")[-1])][:1] or hand
    return act or pos, pos, not act


def _rate(store, group: str, t: dict[str, Array], ends: list[int]) -> float:
    for g in (group, f"{group}/data" if group else "data", f"{group}/meta" if group else "meta"):
        for k, v in _attrs(store, g).items():
            if RATE.match(k) and isinstance(v, (int, float)) and 0 < v < 10_000:
                return float(v)
    clock = next((k for k in t if CLOCK.match(k) and t[k].type in ("f8", "f4")), None)
    if clock:
        v = [r[0] for r in t[clock].values()][: ends[0]]
        steps = sorted(b - a for a, b in zip(v, v[1:]))
        if steps and 1e-3 <= steps[len(steps) // 2] <= 2:
            return round(1 / steps[len(steps) // 2], 1)
    return 0.0


def _episodes(f: Path, note, seen: dict):
    store = Folder(f) if f.is_dir() else Zip(f)
    try:
        for group, buffer in _roots(store):
            at = f"{group}/" if group else ""
            if buffer:
                ends = [int(r[0]) for r in _array(store, f"{at}meta/episode_ends").values()]
                if not ends:
                    continue
                if any(b <= a for a, b in zip([0, *ends], ends)):
                    raise Unreadable("meta/episode_ends is damaged: the ends don't rise")
                every = _tables(store, f"{at}data")
                act, pos, missing = _columns(every)
                if missing and {"action", "actions"} & set(store.names(f"{at}data")):
                    raise Unreadable("data/action is damaged, or not a table of frames and numbers")
                if not act:
                    continue
                n = every[act[0]].shape[0]
                if ends[-1] > n:
                    raise Unreadable(f"cut off: the episodes should have {ends[-1]} frames, there are {n}")
                if ends[-1] < n:
                    note(f"{n - ends[-1]} frames after the last episode's end were left out")
            else:
                every, missing = _tables(store, group), False
                act, pos, _ = _columns(every)
                n = every[act[0]].shape[0] if act and act[0] in every else 0
                ends = [n]
            pos = [k for k in pos if every[k].shape[0] == n]
            if n < 2 or missing and not pos:
                continue
            if n * sum((every[k].shape + (1,))[1] for k in dict.fromkeys(act + pos)) > MOST_VALUES:
                raise Unreadable("too big: more numbers than fit into memory; check a part of the dataset")
            got = {k: every[k].values() for k in dict.fromkeys(act + pos)}
            as_numbers = lambda cols: [tuple(map(float, r)) for r in joined([got[k] for k in cols])] if cols else [()] * n
            a, s = as_numbers(act), as_numbers(pos)
            flag = next((k for k in every if FLAG.search(k.split("/")[-1]) and every[k].shape[0] == n), None)
            said = [bool(r[0]) for r in every[flag].values()] if flag else [None] * n
            fps, more = _rate(store, group, every, ends), {"measured_only": True} if missing else {}
            if missing:
                note("no commands are stored, only what was measured; the measured positions stand in for them")
            start = 0
            for i, end in enumerate(ends):
                if end - start > 1:
                    yield f"{at}{i}" if buffer else group, a[start:end], s[start:end], said[start:end], (act, pos), fps, more
                start = end
        if isinstance(store, Folder):
            seen[f] = store.sha.digest()  # every file that was read, by name and content; its pictures were not
    finally:
        store.close()


def _is_store(p: Path) -> bool:
    return (p / ".zgroup").is_file() or (p / "zarr.json").is_file() or (p / ".zarray").is_file()


def files_of(path: str) -> list[Path]:
    """the Zarr stores at or below a path"""
    p = Path(path)
    if p.is_file():
        return [p] if p.name.lower().endswith(".zarr.zip") else []
    if not p.is_dir():
        return []
    out = []
    for at, folders, files in os.walk(p):
        if _is_store(Path(at)):
            out.append(Path(at))
            folders.clear()
            continue
        out += [Path(at) / f for f in files if f.lower().endswith(".zarr.zip") and here(Path(at) / f)]
    return sorted(out, key=lambda f: _natural(f.as_posix()))


def read(path: str) -> dict:
    """like hdf5.read: actions, states, episodes, said, fps, names, columns, broken, sha256; and notes"""
    seen: dict[Path, bytes] = {}
    return gather(files_of(path), Path(path), lambda f, note: _episodes(f, note, seen), lambda f: seen.pop(f, None) or file_digest(f))
