"""Robot-arm datasets in HDF5 files: one or many episodes per file, in the layouts of ALOHA, robomimic, Isaac Lab and others.

HDF5 has no fixed layout, so the columns are found by rule, and the answer names the ones that were used:
a group with "action" or "actions" in it is an episode; joint positions that are as long and lie in the same group are its arm.
Reads only those numbers, never the pictures. Needs h5py, which is not installed with Quaill Records: pip install h5py
"""
from __future__ import annotations

import hashlib
import re
from pathlib import Path

from .limits import here
from .older import digest as sha256_of

ENDINGS = (".hdf5", ".h5")
ACTION = ("action", "actions")
POSITION = re.compile(r"(^|_)(qpos|joint_pos|joint_position|joint_positions|joint_state|joint_states|joints)($|_)", re.I)
NOT_POSITION = re.compile(r"target|cmd|command|action|desired|goal|(^|_)(vel|velocity|acc|torque|effort|sin|cos|default|limits?)($|_)|^next_", re.I)
MOST_VALUES = 40_000_000  # numbers from one dataset; more doesn't fit into an ordinary computer's memory as Python numbers
PACKED = 20  # of them per byte of the file: real numbers don't pack that small, so a file like that was made to fill the memory
FLAG = re.compile(r"(^|_)(is_)?intervention$", re.I)
MOST_LOOKS = 200_000  # names looked up in one file, and a hundredth of its bytes more: links can lead in circles, or from ten to ten to ten
_looks = [0]
RATE = re.compile(r"^(fps|hz|frequency|control_freq|control_frequency|control_hz|frame_rate)$", re.I)


def files_of(path: str) -> list[Path]:
    p = Path(path)
    found = [p] if p.is_file() else list(p.rglob("*")) if p.is_dir() else []
    return sorted((f for f in found if f.suffix.lower() in ENDINGS and here(f)), key=lambda f: _natural(f.as_posix()))


def _natural(s: str):
    return [(0, int(x), "") if x.isdecimal() else (1, 0, x) for x in re.split(r"(\d+)", s) if x]


class Tangled(Exception):
    pass


def _follow(at, path: str, depth: int):
    for part in path.split("/"):
        if part not in ("", "."):
            at = _get(at, part, depth + 1) if hasattr(at, "keys") and depth < 10 else None
    return at


def _get(group, name: str, depth=0):
    """What a name in this group stands for, or None. HDF5 can point into other files, anywhere and on other computers: such a pointer
    is not followed, because the file's fingerprint wouldn't cover what is read there."""
    import h5py

    _looks[0] -= 1
    if _looks[0] < 0 or group.name and group.name.count("/") > 50:
        raise Tangled
    try:
        link = group.get(name, getlink=True) if group.id.links.get_info(name.encode('utf-8', 'surrogateescape')).type != h5py.h5l.TYPE_EXTERNAL else None
    except (KeyError, RuntimeError):
        return None
    if isinstance(link, h5py.SoftLink):  # the way there may lead through another file as well
        return _follow(group.file["/"] if link.path.startswith("/") else group, link.path, depth)
    x = group.get(name) if link else None
    if isinstance(x, h5py.Dataset) and x.external:
        return None
    if isinstance(x, h5py.Dataset) and x.is_virtual:  # put together from other tables, which may be put together, or lie elsewhere, themselves
        parts = x.virtual_sources()
        if depth > 10 or len(parts) > 1000 or any(s.file_name != "." or _follow(x.file["/"], s.dset_name, depth + 1) is None for s in parts):
            return None
    return x


def _points_away(h, tables: bool) -> bool:
    """does something in this file lie in another one? tables: look at every table too, which takes longer"""
    import h5py

    there = lambda x: isinstance(x, h5py.Dataset) and (x.external or x.is_virtual)  # noqa: E731
    return bool(h.visititems_links(lambda _, k: isinstance(k, h5py.ExternalLink) or None) or tables and h.visititems(lambda _, x: there(x) or None))


def fits(rows: int, wide: int, size: int, before: int = 0) -> bool:
    """a table of this shape, from a file or files of this many bytes"""
    n = before + rows * wide
    return n <= MOST_VALUES or n <= PACKED * size


def _whole_number(x) -> bool:
    """true or false, or a number: bool is a kind of enumeration in HDF5"""
    return x.dtype.kind in "biuf"


def _table(x, length=None) -> bool:
    return hasattr(x, "shape") and len(x.shape) == 2 and x.dtype.kind in "fiu" and 1 <= x.shape[1] <= 200 and (length is None or x.shape[0] == length)


def _inside(group, length=None, path="") -> list[tuple[str, object]]:
    """every table of numbers below this group"""
    out = []
    for k in sorted(group, key=_natural):
        x = _get(group, k)
        if x is None:  # a link to nothing, or to another file
            continue
        if hasattr(x, "keys"):
            if not NOT_POSITION.search(k):
                out += _inside(x, length, f"{path}{k}/")
        elif _table(x, length):
            out.append((path + k, x))
    return out


def _columns(group) -> tuple[list[tuple[str, object]], list[tuple[str, object]]]:
    """(the commands, the measured joint positions) of an episode"""
    name, a = next((k, a) for k in ACTION if (a := _get(group, k)) is not None)
    if hasattr(a, "keys"):
        every = _inside(a)
        act = [(f"{name}/{k}", x) for k, x in every if POSITION.search(k.split("/")[-1])] or [(f"{name}/{k}", x) for k, x in every]
        act = [x for x in act if x[1].shape[0] == act[0][1].shape[0]]
    else:
        act = [(name, a)] if _table(a) else []
    if not act:
        return [], []
    near = [(k, x) for k, x in _inside(group, act[0][1].shape[0]) if POSITION.search(k.split("/")[-1]) and not NOT_POSITION.search(k.split("/")[-1])]
    depth = min((k.count("/") for k, _ in near), default=0)
    return act, [x for x in near if x[0].count("/") == depth]


def _rate(group) -> float:
    for g in (group, *(x for k in group if hasattr(x := _get(group, k), "keys") and len(x) < 40)):
        for where in (g.attrs, g):
            for k in where:
                if RATE.match(k):
                    try:
                        x = _get(g, k) if where is g else where[k]
                        if getattr(getattr(x, "dtype", None), "kind", "f") not in "biufO":  # one text can be declared gigabytes long
                            continue
                        v = float(x[()] if getattr(x, "size", 1) == 1 and hasattr(x, "shape") else x)
                    except (TypeError, ValueError):
                        continue
                    if 0 < v < 10_000:
                        return v
    return 0.0


def _episodes(group, path=""):
    """[(name, group)]"""
    if any(_get(group, k) is not None for k in ACTION):
        yield path.rstrip("/"), group
        return
    for k in sorted(group, key=_natural):
        x = _get(group, k)
        if x is not None and hasattr(x, "keys"):
            yield from _episodes(x, f"{path}{k}/")


def read(path: str) -> dict:
    """{"error"} or the rows of all episodes: actions, states, episodes, said, fps, names, columns, broken, sha256"""
    try:
        import h5py
    except ImportError:
        return {"error": "reading HDF5 datasets needs h5py: pip install \"quaill-records[arms]\""}
    root, sha = Path(path), hashlib.sha256()
    out: dict = {"actions": [], "states": [], "episodes": [], "said": [], "names": [], "broken": [], "notes": [], "columns": None, "fps": 0.0, "without": 0, "rates": []}
    rates, size, total = set(), 0, 0
    for f in files_of(path):
        label = f.name if root.is_file() else f.relative_to(root).as_posix()
        try:
            _looks[0] = MOST_LOOKS + f.stat().st_size // 100
            with h5py.File(f, "r") as h:
                new, much, size, empty = [], 0, size + f.stat().st_size, 0
                for name, g in _episodes(h):
                    act, pos = _columns(g)
                    if not act or act[0][1].shape[0] < 2:
                        empty += 1
                        continue
                    n = act[0][1].shape[0]
                    much += n * sum(x.shape[1] for _, x in act + pos)
                    if not fits(much, 1, size, total) or any(x.chunks and x.chunks[0] * x.chunks[1] > max(MOST_VALUES, PACKED * size) for _, x in act + pos):
                        raise MemoryError
                    join = lambda cols: [tuple(float(v) for part in row for v in part) for row in zip(*(x[()].tolist() for _, x in cols))] if cols else [()] * n
                    flag = next((x for k in g if FLAG.search(k) and hasattr(x := _get(g, k), "shape") and _whole_number(x) and x.shape[:1] == (n,) and x.size <= 200 * n), None)
                    said = [bool(x[0] if isinstance(x, list) else x) for x in flag[()].tolist()] if flag is not None else [None] * n
                    new.append((f"{label}:{name}" if name else label, join(act), join(pos), said, ([k for k, _ in act], [k for k, _ in pos]), _rate(g) or _rate(h)))
                if _points_away(h, not new):
                    out["notes"].append(f"{label}: Something in these files is only a pointer to another file. It was left out: give the file or folder that holds the numbers themselves.")
        except Exception as e:  # one damaged file must not hide the rest
            out["broken"].append(f"{label}: {'more numbers than fit into memory' if isinstance(e, MemoryError) else 'its links lead in circles, or to far more names than a file of this size has' if isinstance(e, (Tangled, RecursionError)) else type(e).__name__}")
            continue
        with f.open("rb") as fh:
            total += much
            out["without"] += empty or not new
            sha.update(sha256_of(fh))
        for name, a, s, said, columns, rate in new:
            i = len(out["names"])
            out["names"].append(name)
            out["actions"] += a
            out["states"] += s
            out["said"] += said
            out["episodes"] += [i] * len(a)
            out["columns"] = out["columns"] or columns
            rates.add(rate)
            out["rates"].append(rate)
    out["fps"] = rates.pop() if len(rates) == 1 else 0.0
    out["sha256"] = sha.hexdigest()
    return out
