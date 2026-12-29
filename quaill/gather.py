"""What the three readers share: the rules for column names, and the loop that turns files into one answer like hdf5.read gives."""
from __future__ import annotations

import hashlib
import re
from array import array
from pathlib import Path

from .older import digest as sha256_of
from .hdf5 import FLAG, MOST_VALUES, NOT_POSITION, POSITION, RATE, _natural  # noqa: F401  the names mean the same in every format

ANGLES = re.compile(r"(^|_)joint_angles?($|_)", re.I)  # joint positions too, by another name
STATE = re.compile(r"^(robot_|agent_|low_dim_)?(state|pos|proprio|proprioception|robot_state)$|^(EEF_state|eef_state)$")
WIDEST = 200


class Unreadable(Exception):
    """can't be read, with words a person understands"""


def is_joints(key: str) -> bool:
    last = key.split("/")[-1]
    return bool(POSITION.search(last) or ANGLES.search(last)) and not NOT_POSITION.search(last)


def is_joint_command(key: str) -> bool:
    last = key.split("/")[-1]
    return bool(POSITION.search(last) or ANGLES.search(last)) and not re.search(r"(^|_)(vel|velocity|torque|effort)($|_)", last, re.I)


def rows(values, width: int) -> list[tuple]:
    """a long line of numbers as rows"""
    v = values.tolist() if isinstance(values, array) else values
    return list(zip(*[iter(v)] * width))


def joined(tables: list[list[tuple]]) -> list[tuple]:
    if len(tables) == 1:
        return tables[0]
    return [tuple(x for part in r for x in part) for r in zip(*tables)]


def file_digest(f: Path) -> bytes:
    with f.open("rb") as fh:
        return sha256_of(fh)


def gather(files: list[Path], root: Path, episodes_of, digest=file_digest) -> dict:
    """episodes_of(file, note) yields (name in the file, actions, states, said, (command columns, position columns), rate, more).
    A file that can't be read is left out and named in "broken"; note(text) goes to "notes"."""
    out: dict = {"actions": [], "states": [], "episodes": [], "said": [], "names": [], "broken": [], "notes": [], "columns": None, "fps": 0.0, "more": [], "without": 0, "rates": []}
    sha, rates, kept = hashlib.sha256(), set(), 0
    for f in files:
        label = f.name if f == root else f.relative_to(root).as_posix()
        new, notes, size = [], [], 0
        try:
            for e in episodes_of(f, notes.append):
                size += len(e[1]) * (len(e[1][0]) + len(e[2][0]))
                if kept + size > MOST_VALUES:
                    raise Unreadable("more numbers than fit into memory; check a part of the dataset")
                new.append(e)
            d = digest(f) if new else b""
        except Unreadable as e:
            out["broken"].append(f"{label}: {e}")
            continue
        except Exception as e:  # one damaged file must not hide the rest
            out["broken"].append(f"{label}: {type(e).__name__}")
            continue
        out["notes"] += [f"{label}: {n}" for n in notes]
        if not new:
            out["without"] += 1
            continue
        kept += size
        sha.update(d)
        for name, a, s, said, columns, rate, more in new:
            i = len(out["names"])
            out["names"].append(f"{label}:{name}" if name else label)
            out["actions"] += a
            out["states"] += s
            out["said"] += said
            out["episodes"] += [i] * len(a)
            out["columns"] = out["columns"] or columns
            out["more"].append(more)
            rates.add(rate)
            out["rates"].append(rate)
    out["fps"] = rates.pop() if len(rates) == 1 else 0.0
    out["sha256"] = sha.hexdigest()
    return out
