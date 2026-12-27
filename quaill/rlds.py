"""Robot datasets in TFRecord files (RLDS: Open X-Embodiment, DROID, the training sets of OpenVLA and others). No TensorFlow needed.

A record is one episode (names like steps/action) or one step (names like action). The file is mapped, not loaded: names and lengths
are read, pictures are stepped over. The lengths in the file are proven by their own checksum; the checksum over a record's content is
NOT checked, because that would mean reading every picture.
"""
from __future__ import annotations

import json
import mmap
import re
import struct
from array import array
from contextlib import contextmanager
from pathlib import Path

from .limits import here
from .gather import FLAG, NOT_POSITION, RATE, STATE, WIDEST, Unreadable, _natural, gather, is_joint_command, is_joints, joined, rows

BYTES, FLOATS, INTS = 1, 2, 3
MOST_FEATURES = 5000  # names in one record
MOST_STEPS = 5_000_000
ONCE = ("is_first", "is_last", "is_terminal", "reward", "discount")  # one number per step
EPISODE = re.compile(r"^(episode_index|episode_id|traj_id|trajectory_id|episode)$", re.I)
COMMAND = re.compile(r"(^|/)actions?(_dict|_abs)?($|/)", re.I)
NOT_HERE = re.compile(r"embedding|noise|prev|mask|pad|delta|velocity|language", re.I)


def files_of(path: str) -> list[Path]:
    p = Path(path)
    found = [p] if p.is_file() else list(p.rglob("*")) if p.is_dir() else []
    return sorted((f for f in found if re.search(r"\.tfrecords?($|[-.])", f.name.lower()) and not f.name.endswith((".part", ".json")) and here(f) and f.is_file()), key=lambda f: _natural(f.as_posix()))


# ---- the file: length, checksum of the length, content, checksum of the content ----
def _table():
    t = []
    for n in range(256):
        for _ in range(8):
            n = (n >> 1) ^ (0x82F63B78 if n & 1 else 0)
        t.append(n)
    return t


_CRC = _table()


def masked_crc(data: bytes) -> int:
    c = 0xFFFFFFFF
    for b in data:
        c = _CRC[(c ^ b) & 255] ^ (c >> 8)
    c ^= 0xFFFFFFFF
    return (((c >> 15) | (c << 17)) + 0xA282EAD8) & 0xFFFFFFFF


def records(m):
    """(from, to) of every record"""
    at, size = 0, len(m)
    while at < size:
        if at + 12 > size:
            raise Unreadable("cut off")
        head = m[at : at + 8]
        if masked_crc(head) != struct.unpack_from("<I", m, at + 8)[0]:
            raise Unreadable("compressed (GZIP TFRecord), can't be read; unpack it first" if m[:2] == b"\x1f\x8b" else "not a TFRecord file, or damaged" if at == 0 else "damaged")
        n = int.from_bytes(head, "little")
        if n + 4 > size - at - 12:
            raise Unreadable("cut off")
        yield at + 12, at + 12 + n
        at += 16 + n


# ---- the content: protobuf, tf.train.Example ----
def _varint(m, at: int, end: int) -> tuple[int, int]:
    v = shift = 0
    while at < end:
        b = m[at]
        at += 1
        v |= (b & 127) << shift
        if b < 128:
            return v, at
        shift += 7
        if shift > 63:
            break
    raise Unreadable("damaged")


def _fields(m, at: int, end: int):
    """(number, kind, from, to) of the fields of one message; from and to enclose the value"""
    while at < end:
        tag, at = _varint(m, at, end)
        kind = tag & 7
        if kind == 0:
            start = at
            _, at = _varint(m, at, end)
        elif kind == 2:
            n, start = _varint(m, at, end)
            at = start + n
        elif kind in (1, 5):
            start, at = at, at + (8 if kind == 1 else 4)
        else:
            raise Unreadable("damaged")
        if at > end:
            raise Unreadable("damaged")
        yield tag >> 3, kind, start, at


def features(m, at: int, end: int) -> dict[str, tuple[int, int, int]]:
    """{name: (type, from, to)} of an Example; from and to enclose the list, which hasn't been read yet"""
    out = {}
    for no, kind, a, b in _fields(m, at, end):
        if (no, kind) != (1, 2):
            continue
        for no, kind, c, d in _fields(m, a, b):
            if (no, kind) != (1, 2):
                continue
            key, value = "", None
            for no, kind, e, f in _fields(m, c, d):
                if (no, kind) == (1, 2):
                    if f - e > 1000:
                        raise Unreadable("damaged")
                    key = m[e:f].decode("utf-8", "replace")
                elif (no, kind) == (2, 2):
                    value = (0, e, e)
                    for no, kind, g, h in _fields(m, e, f):
                        if kind == 2 and no in (BYTES, FLOATS, INTS):
                            value = (no, g, h)
            if value:
                out[key] = value
            if len(out) > MOST_FEATURES:
                raise Unreadable("too many columns")
    return out


def floats(m, f) -> array:
    out = array("f")
    for no, kind, a, b in _fields(m, f[1], f[2]):
        if no == 1 and kind in (2, 5):
            if (b - a) % 4:
                raise Unreadable("damaged")
            out.frombytes(m[a:b])
    if struct.pack("=H", 1) != b"\1\0":
        out.byteswap()
    return out


def ints(m, f) -> list[int]:
    out: list[int] = []
    for no, kind, a, b in _fields(m, f[1], f[2]):
        if no != 1 or kind not in (0, 2):
            continue
        raw = m[a:b]
        if len(raw) > 10 * MOST_STEPS:
            raise Unreadable("too long")
        if raw.isascii():  # flags and small numbers: one byte each
            out += raw
            continue
        at = 0
        while at < len(raw):
            v, at = _varint(raw, at, len(raw))
            out.append(v - (1 << 64) if v >> 63 else v)
    return out


def _count(m, f) -> int:
    return sum(1 for no, *_ in _fields(m, f[1], f[2]) if no == 1)


# ---- features.json ----
def _shapes(folder: Path) -> dict[str, tuple[int, ...]]:
    """{name: shape of one step's value}, from the features.json that TFDS writes beside the records; {} when there is none"""
    out: dict[str, tuple[int, ...]] = {}

    def walk(x, path):
        if not isinstance(x, dict) or len(out) > MOST_FEATURES or path.count("/") > 20:
            return
        inner = x.get("featuresDict")
        if isinstance(inner, dict) and isinstance(inner.get("features"), dict):
            for k, v in inner["features"].items():
                walk(v, f"{path}/{k}" if path else k)
        elif isinstance(x.get("sequence"), dict):
            walk(x["sequence"].get("feature"), path)
        elif isinstance(x.get("sequenceFeature"), dict):
            walk(x["sequenceFeature"].get("feature"), path)
        else:
            t = x.get("tensor") or x.get("scalar") or {}
            dims = (t.get("shape") or {}).get("dimensions") or [] if isinstance(t, dict) else []
            out[path] = tuple(int(d) for d in dims)

    try:
        f = folder / "features.json"
        if f.is_file() and f.stat().st_size < 10_000_000:
            j = json.loads(f.read_text(encoding="utf-8"))
            walk(j, "")
            if not out and isinstance(j, dict):  # written by hand: {name: {"dtype", "shape"}}
                out = {k: tuple(int(d) for d in v["shape"]) for k, v in j.items() if isinstance(v, dict) and isinstance(v.get("shape"), list)}
    except Exception:  # only a help; the records speak for themselves
        return {}
    return out


def _other_format(folder: Path) -> str:
    try:
        f = folder / "dataset_info.json"
        j = json.loads(f.read_text(encoding="utf-8")) if f.is_file() and f.stat().st_size < 50_000_000 else {}
        kind = str(j.get("fileFormat") or "tfrecord").lower()
        return "" if kind.startswith("tfrecord") else kind[:40]
    except Exception:
        return ""


# ---- which columns ----
def pick(names: list[str]) -> tuple[list[str], list[str]]:
    """(commands, measured positions) among the numeric columns. Joint angles first; then the plain "action" and "state"."""
    command = [n for n in names if COMMAND.search(n) and "observation" not in n and not NOT_HERE.search(n)]
    seen = [n for n in names if n not in command and not COMMAND.search(n)]
    joints = [n for n in seen if is_joints(n)]
    if joints:
        depth = min(n.count("/") for n in joints)
        joints = [n for n in joints if n.count("/") == depth]
    act = [n for n in command if is_joint_command(n) and "/" in n] if joints or not any(n in ("action", "actions") for n in command) else []
    act = act or [n for n in command if n in ("action", "actions")] or command
    return act, joints or [n for n in seen if STATE.search(n.split("/")[-1]) and not NOT_POSITION.search(n.split("/")[-1])][:1]


def _table_of(m, f, n: int) -> list[tuple] | None:
    if f[0] == FLOATS:
        v = floats(m, f)
    elif f[0] == INTS:
        v = [float(x) for x in ints(m, f)]
    else:
        return None
    return rows(v, len(v) // n) if n and v and not len(v) % n and len(v) // n <= WIDEST else None


def _steps_in(m, feats, prefix: str, shapes) -> int:
    for k in ONCE:
        f = feats.get(prefix + k)
        if f and f[0] == INTS:
            return len(ints(m, f))
        if f and f[0] == FLOATS:
            return len(floats(m, f))
    for k, f in feats.items():
        if k.startswith(prefix) and COMMAND.search(k) and f[0] == FLOATS and len(shapes.get(k, ())) == 1 and shapes[k][0]:
            return len(floats(m, f)) // shapes[k][0]
    for k, f in feats.items():
        if k.startswith(prefix) and f[0] == BYTES and k.split("/")[-1].startswith("language_instruction"):
            return _count(m, f)
    return 0


def _rate(m, feats) -> float:
    for k, f in feats.items():
        if RATE.match(k.split("/")[-1]) and f[0] in (FLOATS, INTS):
            v = floats(m, f) if f[0] == FLOATS else ints(m, f)
            if len(v) and 0 < v[0] < 10_000:
                return float(v[0])
    return 0.0


def _numbers(m, feats, n, shapes, names) -> dict[str, list[tuple]]:
    out = {}
    for k in names:
        t = _table_of(m, feats[k], n) if len(shapes.get(k, (1,))) <= 1 else None
        if t:
            out[k] = t
    return out


def _episode(m, feats, prefix, shapes):
    """(n, commands, positions, said, columns) or None"""
    n = _steps_in(m, feats, prefix, shapes)
    if n < 1 or n > MOST_STEPS:
        return None
    short = {k[len(prefix):]: k for k, f in feats.items() if k.startswith(prefix) and f[0] in (FLOATS, INTS)}
    act, pos = pick(sorted(short, key=_natural))
    tables = _numbers(m, feats, n, shapes, [short[k] for k in act + pos])
    act, pos = [k for k in act if short[k] in tables], [k for k in pos if short[k] in tables]
    if not act:
        return None
    flag = next((short[k] for k in short if FLAG.search(k.split("/")[-1])), None)
    said = _table_of(m, feats[flag], n) if flag else None
    return n, joined([tables[short[k]] for k in act]), joined([tables[short[k]] for k in pos]) if pos else [()] * n, [bool(x[0]) for x in said] if said else [None] * n, ([short[k] for k in act], [short[k] for k in pos])


@contextmanager
def _content(f: Path):
    with f.open("rb") as fh:
        try:
            m = mmap.mmap(fh.fileno(), 0, access=mmap.ACCESS_READ)
        except OSError:  # in a browser, and on some network drives, a file can't be mapped
            yield fh.read()
            return
        with m:
            yield m


def _episodes(f: Path, note):
    other = _other_format(f.parent)
    if other:
        raise Unreadable(f"stored as {other}, can't be read")
    if not f.stat().st_size:
        raise Unreadable("empty")
    shapes = _shapes(f.parent)
    with _content(f) as m:
        steps: list = []  # one-step records, until their episode ends
        flags, i, bytes_only = [], -1, False
        for i, (a, b) in enumerate(records(m)):
            feats = features(m, a, b)
            prefix = "steps/" if any(k.startswith("steps/") for k in feats) else ""
            bytes_only |= any(f_[0] == BYTES and k in (prefix + "action", prefix + "actions") for k, f_ in feats.items())
            e = _episode(m, feats, prefix, shapes) if prefix or _steps_in(m, feats, "", {}) > 1 else None
            if e:
                if e[0] > 1:
                    yield str(i), *e[1:], _rate(m, feats), {}
                continue
            if prefix:
                continue
            one = _step(m, feats, shapes)
            if one:
                key = next((tuple(ints(m, v)) if v[0] == INTS else bytes(m[v[1] : min(v[2], v[1] + 200)]) for k, v in feats.items() if EPISODE.match(k.split("/")[-1])), None)
                first, last = ((ints(m, feats[k]) or [0])[0] if k in feats and feats[k][0] == INTS else None for k in ("is_first", "is_last"))
                flags.append((first, last))
                if steps and (first or key != steps[-1][5] or one[3] != steps[-1][3]):
                    yield from _flush(steps)
                    steps = []
                steps.append((*one, _rate(m, feats) if not steps else 0.0, key, i))
                if len(steps) > MOST_STEPS:
                    raise Unreadable("too long")
        wrong = sum(p[1] is not None and q[0] is not None and bool(p[1]) != bool(q[0]) for p, q in zip(flags, flags[1:]))
        if wrong:  # where one episode ends the next begins, or the order isn't the order of time
            raise Unreadable("its steps are stored in shuffled order, so there is no motion to look at")
        yield from _flush(steps)
        if bytes_only:
            note("its commands are stored as bytes, which can't be read")


def _step(m, feats, shapes):
    """one record that is one step: (command, position, said, columns)"""
    names = {k: f for k, f in feats.items() if f[0] in (FLOATS, INTS)}
    act, pos = pick(sorted(names, key=_natural))
    tables = _numbers(m, names, 1, shapes, act + pos)
    act, pos = [k for k in act if k in tables], [k for k in pos if k in tables]
    if not act:
        return None
    flag = next((names[k] for k in names if FLAG.search(k.split("/")[-1])), None)
    said = _table_of(m, flag, 1) if flag else None
    return joined([tables[k] for k in act])[0], joined([tables[k] for k in pos])[0] if pos else (), bool(said[0][0]) if said else None, (act, pos)


def _flush(steps):
    if len(steps) > 1:
        yield str(steps[0][6]), [s[0] for s in steps], [s[1] for s in steps], [s[2] for s in steps], steps[0][3], steps[0][4], {}


def read(path: str) -> dict:
    """like hdf5.read: actions, states, episodes, said, fps, names, columns, broken, sha256; and notes"""
    return gather(files_of(path), Path(path), _episodes)
