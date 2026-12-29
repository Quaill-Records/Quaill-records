"""Robot-arm datasets in the LeRobot layout (meta/info.json, data/**/*.parquet) or in HDF5 (hdf5.py), RLDS (rlds.py) or Zarr files (zarr_dir.py): which frames did a person make?

Reads only the numbers, never the videos. If the dataset says itself when a person took over, both answers are compared.
Needs pyarrow, which is not installed with Quaill Records: pip install pyarrow
"""
from __future__ import annotations

import hashlib
import json
import math
import re
from collections import Counter
from pathlib import Path

from . import hdf5, rlds, zarr_dir
from .checks.armdim import gathers
from .checks.armgrid import person_moved
from .checks.delivery import altered, delivery, delivery_lines, figures
from .checks.gaps import STUCK, missing_time
from .checks.follow import follow, stands_still, told
from .checks.mixed import mixed, other_unit
from .checks.seams import planned
from .findings import clean
from .hdf5 import fits
from .limits import here
from .older import digest as sha256_of

FLAGS = ("intervention", "is_intervention", "complementary_info.is_intervention")
COLLECTOR = "collector_policy_id"  # who made the frame, in some datasets: "human" or a policy's name
MEASURED = 0.3
FEW = 0.02  # of an episode: less than this is an edge, not a disagreement


def _reader(path: str):
    """the module that reads this kind of dataset, when it isn't a LeRobot folder"""
    if (Path(path) / "meta" / "info.json").is_file():
        return None
    return next((r for r in (hdf5, rlds, zarr_dir) if r.files_of(path)), None)


def is_dataset(path: str) -> bool:
    p = Path(path)
    return (p.is_dir() and (p / "meta" / "info.json").is_file() and (p / "data").is_dir()) or _reader(path) is not None


def _one(x):
    return x[0] if isinstance(x, (list, tuple)) and x else x


def measured_not_sent(actions, states, episodes) -> bool:
    """Are the "actions" really the arm's measured position? Its own sensors count in steps as well, whoever moves it.
    Then the same whole rows turn up in the measured state within a few frames, over and over while the arm moves."""
    same = moves = 0
    for i in range(1, len(actions)):
        a = actions[i]
        if a == actions[i - 1] or episodes[i] != episodes[i - 1]:
            continue
        moves += 1
        same += any(0 <= j < len(states) and states[j][: len(a)] == a for j in range(i - 2, i + 6))
    return moves > 0 and same > MEASURED * moves


def copied_columns(actions, states, episodes) -> set[int]:
    """The command columns that only repeat a measured one, always the same number of frames apart: the legs of a robot whose arms are
    driven, say. Their steps are the robot's own sensors and say nothing about a person. Real commands came to 48% at most, copies to 100%."""
    across = max(map(len, states), default=0)
    if not across or len(actions) < 60:
        return set()
    out, wide = set(), len(actions[0])
    for j in range(wide):
        moves = [i for i in range(6, len(actions) - 6) if actions[i][j] != actions[i - 1][j] and actions[i][j] and episodes[i - 6] == episodes[i + 6]]
        if len(moves) < 50:
            continue
        moves = moves[:: max(1, len(moves) // 300)]
        for c in [j] if across == wide else range(across):
            if any(sum(len(states[i + k]) > c and states[i + k][c] == actions[i][j] for i in moves) > 0.9 * len(moves) for k in range(-3, 6)):
                out.add(j)
                break
    return out


def says_nothing_new(actions, states, episodes) -> list[int]:
    """The episodes in which every command is the position the arm already has in that same frame. The next frame's position would at least be a goal."""
    count: dict[int, dict[int, list[int]]] = {}  # episode -> joint -> [frames in which it moves, of these the same]
    for i in range(1, len(actions)):
        a, s, p = actions[i], states[i], states[i - 1]
        if s and s != p and len(a) == len(s) == len(p) and episodes[i] == episodes[i - 1]:
            c = count.setdefault(episodes[i], {})
            for j in range(len(s)):
                if s[j] != p[j]:
                    x = c.setdefault(j, [0, 0])
                    x[0] += 1
                    x[1] += abs(a[j] - s[j]) <= 0.02 * abs(s[j] - p[j])  # noise in the last digits doesn't make it news
    out = []
    for e, c in count.items():
        moving = [same > 0.98 * moves for moves, same in c.values() if moves >= 50]
        if moving and sum(moving) >= 0.8 * len(moving) and (len(moving) >= 5 or all(moving)):  # one gripper with a command of its own doesn't help the arm
            out.append(e)
    return out


def idle_share(actions, episodes) -> float | None:
    """How much of the recording is waiting: for a second or so, no command leaves a hundredth of its joint's range."""
    if len(actions) < 100:
        return None
    lo, hi = list(map(min, zip(*actions))), list(map(max, zip(*actions)))
    use = [j for j in range(len(lo)) if hi[j] > lo[j]]
    idle = whole = 0
    for i in range(0, len(actions) - 30, 30):
        if episodes[i] == episodes[i + 29]:
            whole += 1
            part = actions[i : i + 30 : 3]
            idle += all(max(r[j] for r in part) - min(r[j] for r in part) <= 0.01 * (hi[j] - lo[j]) for j in use)
    return idle / whole if whole and use else None


def _nothing_new_lines(d: dict) -> list[str]:
    n, of = len(d.get("nothing_new") or []), d.get("episode_count", 0)
    if not n:
        return []
    L = ["", f"THE COMMANDS SAY NOTHING NEW{'' if n == of else f' in {n} of {of} episodes'}. Each one is exactly the position the arm already has in the same frame. A model trained on them learns to stay where it is, unless whoever trains it takes a later frame as the goal."]
    if n < of:
        L.append("  The other episodes don't do that, or the arm hardly moves in them, so one word may mean two things in this dataset. First ones: " + ", ".join(map(str, d["nothing_new"][:12])))
    return L


COMPUTED = re.compile(r"eef|(^|_)ee_|euler|quat|cartesian|tcp|pose|(^|_)rot_|(^|_)pos_[xyz]($|_)", re.I)


def _joints(info: dict) -> list[int] | None:
    """Which measured columns are joints, when the dataset also holds the hand's position worked out from them. That one follows the joints
    in curves and with noise of its own, and hides the double steps of lost frames."""
    try:
        names = info["features"]["observation.state"]["names"]
    except (KeyError, TypeError):
        return None
    if isinstance(names, dict):
        names = next((v for v in names.values() if isinstance(v, list)), None)
    if not isinstance(names, list) or not any(COMPUTED.search(str(n)) for n in names):
        return None
    keep = [i for i, n in enumerate(names) if not COMPUTED.search(str(n)) and "gripper" not in str(n).lower()]
    return keep if len(keep) >= 5 else None


def _split_columns(schema) -> tuple[list[str], list[str]]:
    """(commands, measured positions) of a dataset that keeps every part of the robot in a column of its own, like action.left_arm.
    The parts that both have; without any in common, all commands and every part that isn't the pose of a hand or a flag."""
    def parts(prefix):
        out = {}
        for n in schema.names:
            t = schema.field(n).type
            listed = str(t).startswith(("list", "fixed_size_list", "large_list"))
            inner = str(t.value_type) if listed else str(t)
            if n.startswith(prefix) and inner in ("float", "double", "halffloat") and not re.search(r"pose|valid|(^|[._])(vel|velocity|torque|effort|current_a)($|[._])", n[len(prefix):]):
                out[n[len(prefix):]] = n
        return out

    a, s = parts("action."), parts("observation.state.")
    both = [k for k in a if k in s]
    return ([a[k] for k in both], [s[k] for k in both]) if both else (list(a.values()), list(s.values()))


def _numbers_in(about, columns: set[str]) -> int:
    """how many numbers these columns of a parquet file say they have, before anything is unpacked"""
    inside = tuple(f"{c}." for c in columns)  # a list's numbers go by names like action.list.element
    return sum(c.num_values for g in range(about.num_row_groups) for j in range(about.num_columns) if (c := about.row_group(g).column(j)).path_in_schema in columns or c.path_in_schema.startswith(inside))


def _joined(table, columns) -> list[tuple[float, ...]]:
    cols = [table[c].to_pylist() for c in columns]
    return [tuple(math.nan if v is None else float(v) for part in row for v in (part if isinstance(part, (list, tuple)) else (part,))) for row in zip(*cols)]


def _from_files(path: str, reader) -> dict:
    d = reader.read(path)
    if d.get("error"):
        return {"dataset": path, "error": d["error"]}
    if not d["actions"]:
        return {"dataset": path, "error": "no episode with commands was found in its files" + (f"; {len(d['broken'])} can't be read, first {d['broken'][0]}" if d["broken"] else "") + "".join(f". {n.split(': ', 1)[-1]}" for n in (d.get("notes") or [])[:1])}
    widths = {len(a) for a in d["actions"]}
    if len(widths) > 1:
        return {"dataset": path, "error": f"its episodes have different numbers of command columns ({', '.join(map(str, sorted(widths)))}); check them separately"}
    out = {"dataset": path, "sha256": d["sha256"], "frames": len(d["actions"]), "fps": d["fps"], "damaged_files": d["broken"], "own_label": any(x is not None for x in d["said"]), "names": d["names"], "columns": d["columns"], "notes": d.get("notes") or [], "without": d.get("without", 0), "rates": d.get("rates") or []}
    r = _answer(out, d["actions"], d["states"], d["episodes"], d["said"], [False] * len(d["actions"]))
    if any(m.get("measured_only") for m in d.get("more") or []):  # it stores no commands, and doesn't claim to
        r["nothing_new"] = []
    return r


def check_dataset(path: str) -> dict:
    """{"dataset", "error"} or the answer, one row per episode"""
    reader = _reader(path)
    if reader:
        return _from_files(path, reader)
    try:
        import pyarrow.parquet as pq
    except ImportError:
        return {"dataset": path, "error": "reading LeRobot datasets needs pyarrow: pip install \"quaill-records[arms]\""}
    p = Path(path)
    try:
        info = json.loads((p / "meta" / "info.json").read_text(encoding="utf-8"))
        fps = float(info.get("fps") or 0)
        fps = fps if math.isfinite(fps) and fps > 0 else 0.0
    except (OSError, ValueError, AttributeError, TypeError, RecursionError) as e:
        return {"dataset": path, "error": "meta/info.json can't be read: " + (e.strerror or type(e).__name__ if isinstance(e, OSError) else str(e)).lower()}  # not the whole message: it holds the path, with the user's name
    actions: list[tuple[float, ...]] = []
    episodes: list[int] = []
    said: list[bool | None] = []
    states: list[tuple[float, ...]] = []
    maker: list[bool] = []  # another column says a person made the frame
    broken = []
    columns = None
    came: Counter = Counter()
    writers: dict[str, list[str]] = {}
    clock: dict[str, dict[int, list]] = {"timestamp": {}, "frame_index": {}}
    sha, size, much = hashlib.sha256(), 0, 0
    for f in sorted((p / "data").rglob("*.parquet")):
        try:
            here(f)
            about = pq.read_metadata(f)
            size += f.stat().st_size
            schema = pq.read_schema(f)
            names = schema.names
            act, pos = (["action"], ["observation.state"] if "observation.state" in names else []) if "action" in names else _split_columns(schema)
            if "episode_index" not in names:
                return {"dataset": path, "error": f"{f.relative_to(p).as_posix()} has no column episode_index, so its episodes can't be told apart"}
            if not act:
                return {"dataset": path, "error": f"no column with commands was found in {f.relative_to(p).as_posix()}; it has {', '.join(names[:12])}"}
            flag = next((n for n in FLAGS if n in names), None)
            who_col = next((n for n in names if n.endswith(COLLECTOR)), None)
            count = [c for c in clock if c in names]
            much += _numbers_in(about, {*act, *pos})
            if not fits(much, 1, size):
                raise MemoryError
            t = pq.read_table(f, columns=[*act, *pos, "episode_index", *count] + ([flag] if flag else []) + ([who_col] if who_col else []))
            rows = _joined(t, act)
            eps = [int(_one(x)) for x in t["episode_index"].to_pylist()]
            says = [bool(_one(x)) for x in t[flag].to_pylist()] if flag else [None] * len(rows)
            made = [_one(x) == "human" for x in t[who_col].to_pylist()] if who_col else [False] * len(rows)
            seen = _joined(t, pos) if pos else [()] * len(rows)
            counted = {c: [_one(x) for x in t[c].to_pylist()] for c in count}
        except Exception as e:  # one damaged file must not hide the rest
            broken.append(f"{f.relative_to(p).as_posix()}: {'more numbers than fit into memory' if isinstance(e, MemoryError) else type(e).__name__}")
            continue
        with f.open("rb") as fh:
            sha.update(sha256_of(fh))
        kind = next((k.decode() for k in (b"huggingface", b"pandas") if k in (about.metadata or {})), "")
        writers.setdefault(f"{about.created_by}{' with ' + kind if kind else ''}", []).append(f.relative_to(p).as_posix())
        columns = None if act == ["action"] else (act, pos)
        actions += rows
        episodes += eps
        said += says
        states += seen
        maker += made
        came.update(eps)
        for c, v in counted.items():
            for e, x in zip(eps, v):
                clock[c].setdefault(e, []).append(math.nan if x is None else x)
    if len({len(a) for a in actions}) > 1:
        return {"dataset": path, "error": "its files hold different numbers of command columns: " + ", ".join(map(str, sorted({len(a) for a in actions})))}
    if not actions:
        return {"dataset": path, "error": "no frame could be read" + (f" ({len(broken)} damaged file(s))" if broken else "")}
    if 1 + sum(a != b for a, b in zip(episodes, episodes[1:])) > len(came):  # an episode's rows needn't lie together in the files, and every check goes from the first row of an episode to its last
        order = sorted(range(len(episodes)), key=episodes.__getitem__)
        actions, states, said, maker, episodes = ([x[i] for i in order] for x in (actions, states, said, maker, episodes))
    out = {"dataset": path, "sha256": sha.hexdigest(), "frames": len(actions), "fps": fps, "damaged_files": broken, "own_label": any(x is not None for x in said), "columns": columns}
    out["delivery"] = delivery(path, {**info, "fps": fps}, dict(came), clock["timestamp"], clock["frame_index"], len(broken))
    out["delivery"]["writers"] = writers
    if columns is None and not broken:
        out["delivery"]["altered"] = altered(figures(p), {"action": actions, "observation.state": states}, episodes)
    return _answer(out, actions, states, episodes, said, maker, None if columns else _joints(info))


def _finite(actions, states, episodes):
    """No check can count with a value that isn't a number. A command column without any is left out, a single bad command is replaced by the one
    before it, and a bad position by none. Returns the frames that were bad as well: also those of a column that was left out though it has
    numbers elsewhere."""
    if all(all(map(math.isfinite, a)) for a in actions) and all(all(map(math.isfinite, s)) for s in states):
        return actions, states, set()
    bad: set[int] = set()
    def whole(rows):
        full = [r for r in rows if r]  # an episode without positions doesn't take them from the others
        wide = min(map(len, full), default=0)
        good = [sum(math.isfinite(r[j]) for r in full) for j in range(wide)]
        keep = [j for j in range(wide) if good[j] > 0.5 * len(full)]
        lost = [j for j in range(wide) if 0 < good[j] <= 0.5 * len(full)]
        if lost:
            bad.update(i for i, r in enumerate(rows) if r and not all(math.isfinite(r[j]) for j in lost))
        return [tuple(r[j] for j in keep) if r else () for r in rows]
    actions, states = whole(actions), whole(states)
    first = next((a for a in actions if all(map(math.isfinite, a))), actions[0])
    for i, a in enumerate(actions):
        if not all(map(math.isfinite, a)):
            bad.add(i)
            actions[i] = actions[i - 1] if i and episodes[i] == episodes[i - 1] else first
    for i, s in enumerate(states):
        if not all(map(math.isfinite, s)):
            bad.add(i)
            states[i] = ()
    return actions, states, bad


def _answer(out, actions, states, episodes, said, maker, joints=None) -> dict:
    fps = out["fps"]
    wide = max(map(len, states), default=0)
    actions, states, bad = _finite(actions, states, episodes)
    out["not_numbers"], out["holes"] = len(bad), dict(sorted(Counter(episodes[i] for i in bad).items()))  # frames, and frames of each episode
    if wide != max(map(len, states), default=0):
        joints = None  # a column was left out, so their numbers no longer fit
    out["episode_frames"] = dict(Counter(episodes))
    out["episode_count"] = len(out["episode_frames"])
    out["repeated"] = repeated(actions, episodes)
    out["marks"] = marks(actions, episodes)
    out["places"] = dict(marks(states, episodes))  # the same commands with other positions are no copy of the recording
    out["idle"] = idle_share(actions, episodes)
    out["mixed"] = mixed(states, episodes) if any(states) else None
    out["unit"] = other_unit(states if any(states) else actions, episodes)
    out["follow"] = follow(actions, states, episodes)
    out["still"] = stands_still(actions, states, episodes, fps)
    copied = copied_columns(actions, states, episodes)
    sent = [tuple(x for j, x in enumerate(a) if j not in copied) for a in actions] if copied else actions
    out["copied_columns"] = sorted(copied)
    out["planned"] = planned_episodes(sent if sent[0] else actions, episodes, said, maker, fps)
    if joints and wide <= max(joints):
        joints = None
    out["missing_time"] = missing_time([tuple(s[j] for j in joints if j < len(s)) for s in states] if joints else states, episodes)
    out["nothing_new"] = says_nothing_new(actions, states, episodes)
    if not sent[0] or measured_not_sent(actions, states, episodes):
        return {**out, "can_tell": False, "measured": True, "episodes": []}
    hit = person_moved(sent)
    if hit is None:
        read = [i for i, s in enumerate(states) if s]  # not every frame has a position
        out["gathers"] = gathers([sent[i] for i in read], [tuple(x for j, x in enumerate(states[i]) if j not in copied) for i in read]) if wide == len(actions[0]) else None
        return {**out, "can_tell": False, "episodes": []}
    who, steps = hit
    rows = {}
    for e, w, s, m in zip(episodes, who, said, maker):
        r = rows.setdefault(e, {"episode": e, "frames": 0, "person": 0, "label_person": 0, "person_not_labeled": 0, "said_elsewhere": 0})
        r["frames"] += 1
        r["person"] += w
        r["label_person"] += bool(s)
        r["person_not_labeled"] += w and s is False
        r["said_elsewhere"] += w and s is False and m
    both = {e for e, r in rows.items() if r["person"] > 0.9 * r["frames"]}  # frames lost at a beat look like a plan; a plan put on a device's steps looks like a person
    out["both"] = [p["episode"] for p in out["planned"] if p["episode"] in both]
    out["planned"] = [p for p in out["planned"] if p["episode"] not in both]
    return {**out, "can_tell": True, "joints_with_steps": len(steps), "joints": len(sent[0]), "person": sum(who), "person_not_labeled": sum(r["person_not_labeled"] for r in rows.values()), "episodes": [rows[e] for e in sorted(rows)]}


def planned_episodes(actions, episodes, said, maker, fps) -> list[dict]:
    """episodes whose motion was worked out in pieces of a fixed length: software made them (checks/seams.py)"""
    out, i = [], 0
    while i < len(actions):
        k = i
        while k < len(actions) and episodes[k] == episodes[i]:
            k += 1
        p = planned([(int((n - i) * 1e9 / (fps or 30)), actions[n]) for n in range(i, k)])
        if p:
            by = sum(bool(said[n]) or maker[n] for n in range(i, k))
            inside = lambda n: any(a <= (n - i) * 1e9 / (fps or 30) < b for a, b in p["with"])
            out.append({"episode": episodes[i], "frames": k - i, "steps": p["steps"], "sure": round(p["sure"], 1), "label_person": by, "beat_labeled_person": sum((bool(said[n]) or maker[n]) and inside(n) for n in range(i, k)), "without": [[round(a / 1e9, 2), round(b / 1e9, 2)] for a, b in p["without"]]})
        i = k
    return out


def repeated(actions, episodes) -> list[list[int]]:
    """episodes that hold the very same commands as another one: a copy, or a recording that was played back"""
    seen: dict[str, list[int]] = {}
    for e, h in marks(actions, episodes):
        seen.setdefault(h, []).append(e)
    return [v for v in seen.values() if len(v) > 1]


def marks(actions, episodes) -> list[tuple[int, str]]:
    """a hash of every episode's commands, to find the same one again, in another dataset too"""
    out, i = [], 0
    while i < len(actions):
        k = i
        while k < len(actions) and episodes[k] == episodes[i]:
            k += 1
        if k - i >= 30 and len(set(actions[i:k])) >= 10:
            out.append((episodes[i], hashlib.sha256(repr(actions[i:k]).encode()).hexdigest()))
        i = k
    return out


def called_a_persons(d: dict) -> list[dict]:
    """episodes that the dataset calls a person's work from end to end, and that software planned"""
    return [r for r in d.get("planned", []) if r["label_person"] > 0.98 * r["frames"]]


def _planned_lines(d: dict) -> list[str]:
    rows = d.get("planned") or []
    same = d.get("repeated") or []
    twice = ["", f"THE SAME COMMANDS TWICE OR MORE in {sum(map(len, same))} episodes, to the last digit: a copy, or a recording that was played back. " + "; ".join(" = ".join(map(str, g[:6])) for g in same[:10]) + ("; and more" if len(same) > 10 else "")] if same else []
    if not rows:
        return twice
    n = d["episode_count"]
    common = max({r["steps"] for r in rows}, key=lambda s: (sum(r["steps"] == s for r in rows), -s))
    L = ["", f"SOFTWARE PROBABLY MOVED THE ARM in {len(rows)} of {n} episode(s): the motion jolts at a fixed beat, mostly every {common} frames, because it was worked out in pieces of that length.",
         "  Many learned policies do that; no recording of a person did so far. The other episodes can be a person's, or software's that leaves no such mark."]
    bad = called_a_persons(d)
    if bad:
        L.append(f"  NOT WHAT THE DATASET SAYS in {len(bad)} of them, which it calls a person's from end to end: episodes " + ", ".join(str(r["episode"]) for r in bad[:40]) + (f" and {len(bad) - 40} more" if len(bad) > 40 else ""))
    gone = [r for r in rows if r["without"]]
    if gone:
        L.append(f"  In {len(gone)} of them the beat stops for a while. A person may have taken over there: " + "; ".join(f"episode {r['episode']}, {', '.join(f'{a:.0f}-{b:.0f} s' for a, b in r['without'][:3])}" for r in gone[:8]) + ("; and more" if len(gone) > 8 else ""))
    return L + twice


def _missing_lines(d: dict) -> list[str]:
    m = d.get("missing_time")
    if not m:
        return []
    cut = m.get("leaps") or []
    there = ["", f"THE ARM IS SUDDENLY SOMEWHERE ELSE in {len(cut)} place(s), farther than it ever moves in one frame. A piece may be cut out there, or a sensor reading is wrong. Look at the video: "
             + "; ".join(f"episode {e}, frame {t}" for e, t in cut[:10]) + (f"; and {len(cut) - 10} more" if len(cut) > 10 else "")] if cut else []
    if m.get("stuck", 0) >= STUCK:
        there += ["", f"THE ARM'S POSITION IS OLD in {m['stuck']:.0%} of the frames where it moves fast: every joint repeats the frame before to the last digit, then catches up. It was read less often than " + (f"the {d['fps']:g} times a second the dataset states, about {(1 - m['stuck']) * d['fps']:.0f} times" if d.get("fps") else "the frames were stored") + ". Nothing need be missing, but picture and position don't belong to the same moment there."]
    if m.get("stretched"):
        n = m["stretched"]
        there += ["", f"READINGS WERE PROBABLY FILLED IN: only one in {n} looks like a true reading of the arm, and the others lie between their neighbours, as a program puts them. " + (f"The arm was then read about {d['fps'] / n:g} times a second, not the {d['fps']:g} the dataset states." if d.get("fps") else "") + " That is a usual step when a recording is brought to another rate; the dataset should say so."]
    x = d.get("mixed") or {}
    for k, what in (("other", "ANOTHER ARM OR CALIBRATION"), ("none", "NOT READ FROM THE SAME SENSORS")):
        if x.get(k):
            there += ["", f"{what} in {len(x[k])} of {x['of']} episodes: " + ", ".join(map(str, x[k][:40])) + (" and more" if len(x[k]) > 40 else "") + (". Their joint readings come in steps of another size than everywhere else. A new calibration in between does that too." if k == "other" else ". Their joint readings come in no steps at all, and those of the others do. They may have been smoothed, computed or simulated.")]
    if u := d.get("unit"):
        there += ["", f"ANOTHER UNIT in {len(u)} of {d['episode_count']} episodes: " + ", ".join(map(str, list(u)[:40])) + (" and more" if len(u) > 40 else "") + ". " + next(iter(u.values()))[0].upper() + next(iter(u.values()))[1:] + "."]
    if s := d.get("still"):
        there += ["", f"THE ARM'S POSITION STANDS STILL WHILE ITS COMMANDS MOVE in {len(s)} of {d['episode_count']} episodes. An emergency stop, an arm that is switched off or a reading that broke off does that. " + "; ".join(f"episode {e}, {n} frames from frame {t}" for e, (t, n) in list(s.items())[:10]) + (f"; and {len(s) - 10} more" if len(s) > 10 else "")]
    if odd := told(d.get("follow")):
        there += ["", f"THE ARM DOESN'T FOLLOW ITS COMMANDS THE WAY IT DOES ELSEWHERE in {len(odd)} of {d['follow']['read']} episodes. Another scale, another zero or another delay between command and position does that, and so does an arm that is held back. Joints are counted from 0."]
        there += [f"  episode {e}: {'; '.join(x)}" for e, x in list(sorted(odd.items()))[:12]] + ([f"  and {len(odd) - 12} more"] if len(odd) > 12 else [])
    return _double_lines(d, m) + there


def _double_lines(d: dict, m: dict) -> list[str]:
    if m["answer"] == "can't tell" and m.get("stretched"):
        return ["", "ARE READINGS MISSING? Can't tell: some were filled in, and that would hide it."]
    if m["answer"] == "can't tell" and m.get("stuck", 0) >= STUCK:
        return ["", "ARE READINGS MISSING? Can't tell: the arm's position was read too seldom to see it."]
    if m["answer"] == "can't tell":
        return ["", "ARE READINGS MISSING? Can't tell: the arm moved too little, or too unevenly, to see it."]
    if m["answer"] == "none found":
        return ["", f"NO SIGN OF MISSING READINGS in {m['visible']:,} frames where it could be seen. A loss of one frame in a hundred can go unnoticed."]
    eps = sorted(m["episodes"], key=lambda e: -len(m["episodes"][e]))
    some = "" if m["among"] == m["of"] else f" in {m['among']} of the {m['of']} episodes"
    L = ["", f"READINGS ARE PROBABLY MISSING{some}. In {m['double_steps']} places all joints moved about twice as far in one frame as in the frames around it. It could be seen in {m['visible']:,} frames; the rest of the time the arm moved too little or too unevenly."]
    if m["every"]:
        L.append(f"  {m['on_the_beat']} of the {m['double_steps']} keep a rhythm of {m['every']} frames. A robot that waits there for its model does that, when the wait isn't recorded.")
    L.append("  Either whole frames were lost, camera and all, and the recording is shorter than what happened. Or only the arm's readings skip, because it was read at another rate, and the camera went on. The arm can't show which: look whether the picture jumps there too. A time column that is only the frame number divided by the frame rate shows neither.")
    L.append("  most in episodes " + ", ".join(f"{e} ({len(m['episodes'][e])})" for e in eps[:12]) + (f" and {len(eps) - 12} more" if len(eps) > 12 else ""))
    return L


def disagreeing(d: dict) -> list[dict]:
    return [r for r in d["episodes"] if d["own_label"] and r["person_not_labeled"] > FEW * r["frames"]]


def explained(d: dict) -> list[dict]:
    """The disagreeing episodes that another column of the same dataset does call a person's"""
    return [r for r in disagreeing(d) if r["said_elsewhere"] > 0.98 * r["person_not_labeled"]]


def _text(lines: list[str]) -> str:
    return "\n".join(map(clean, lines))


def render_dataset(d: dict) -> str:
    if d.get("error"):
        return clean(f"UNREADABLE: {d['error']}")
    long = f", {d['frames'] / d['fps'] / 60:.1f} min" if d["fps"] else ""
    L = [f"{d['dataset']}   {d['frames']:,} frames{long}", ""]
    if d.get("columns"):
        act, pos = d["columns"]
        L += [f"Read from: commands {', '.join(act)}; arm's position {', '.join(pos) or 'not found'}." + ("" if d["fps"] else " The files don't state a frame rate."), ""]
    if d.get("notes"):
        L[-1:] = [*sorted(set(n.split(": ", 1)[-1] for n in d["notes"]))[:5], ""]
    if d.get("names"):
        L[-1:] = [f"Episodes are numbered in the order of the files: 0 is {d['names'][0]}, {len(d['names']) - 1} is {d['names'][-1]}.", ""]
    if d["damaged_files"]:
        L += [f"{len(d['damaged_files'])} damaged file(s) left out: {', '.join(d['damaged_files'][:5])}", ""]
    if d.get("not_numbers"):
        H = sorted((d.get("holes") or {}).items(), key=lambda h: -h[1])
        L += [f"{d['not_numbers']:,} frame(s) hold a value that isn't a number. The bad readings were left out." + (" Most in episodes " + ", ".join(f"{e} ({n:,})" for e, n in H[:12]) + (f" and {len(H) - 12} more" if len(H) > 12 else "") + "." if H else ""), ""]
    if len(states := sorted({r for r in d.get("rates") or [] if r})) > 1:
        L += [f"Its files state different frame rates ({', '.join(f'{r:g}' for r in states)}), so its length isn't given.", ""]
    if d.get("without"):
        L += [f"{d['without']:,} of its files, or groups in them, hold no episode with commands. They aren't in the numbers below.", ""]
    if d.get("copied_columns") and not d.get("measured"):
        n = len(d["copied_columns"])
        L += [f"{n} of the command columns only repeat{'s' if n == 1 else ''} what the robot measured about itself; {'it was' if n == 1 else 'they were'} left out. Counting from 0: {', '.join(map(str, d['copied_columns'][:40]))}.", ""]
    if d.get("measured"):
        L.append("CAN'T TELL whether a person moved this arm. The actions in this dataset are the arm's own measured positions, not the commands it was sent.")
        return _text([*L, *_planned_lines(d), *_nothing_new_lines(d), *_missing_lines(d), *delivery_lines(d)])
    if g := d.get("gathers"):
        if not g["changed"]:
            L.append("A PERSON PROBABLY MOVED THIS ARM.")
            L.append(f"On {g['joints']} of {g['of']} joints the commands sit on the same steps that the arm's own sensors count in, as those of a hand-moved arm do. The usual test, which also says in which frames, was unsure here. This is no proof.")
            return _text([*L, *_planned_lines(d), *_nothing_new_lines(d), *_missing_lines(d), *delivery_lines(d)])
        L.append("A PERSON PROBABLY MOVED THIS ARM, AND ITS COMMANDS WERE CHANGED AFTERWARDS.")
        L.append(f"On {g['joints']} of {g['of']} joints the commands gather around the steps that the arm's own sensors count in, without sitting on them. A person's commands do that once they were smoothed, or noise was added. Software's normally lie anywhere. This is no proof, and can't tell which frames.")
        return _text([*L, *_planned_lines(d), *_nothing_new_lines(d), *_missing_lines(d), *delivery_lines(d)])
    if not d["can_tell"]:
        L.append("CAN'T TELL whether a person moved this arm. Its commands don't sit on the steps of a hand-moved device.")
        L.append("Either nobody moved it by hand, or the steps are gone: rounded commands, joint angles turned into hand positions, or too short a recording.")
        return _text([*L, *_planned_lines(d), *_nothing_new_lines(d), *_missing_lines(d), *delivery_lines(d)])
    eps = d["episodes"]
    if d.get("both"):
        L += [f"THE SIGNS CONTRADICT EACH OTHER in {len(d['both'])} episode(s): commands on the steps of a hand-moved device, and a beat as if software had planned them. Either frames were lost at a beat, or software's commands were put on such steps. Don't take the answer below for these: episodes " + ", ".join(map(str, d["both"][:40])) + (" and more" if len(d["both"]) > 40 else ""), ""]
    whole, none = [r for r in eps if r["person"] > 0.9 * r["frames"]], [r for r in eps if r["person"] <= FEW * r["frames"]]
    L += [
        f"A PERSON PROBABLY MOVED THE ARM in {100 * d['person'] / d['frames']:.1f}% of the frames.",
        f"  episodes moved by a person throughout   {len(whole)} of {len(eps)}",
        f"  episodes with a person for a part       {len(eps) - len(whole) - len(none)}",
        f"  episodes where none was found           {len(none)}",
    ]
    if d["own_label"]:
        bad = disagreeing(d)
        L.append("")
        if bad:
            L.append(f"NOT WHAT THE DATASET'S OWN LABEL SAYS in {len(bad)} episode(s): a person's commands in frames labeled as no intervention.")
            known = len(explained(d))
            if known:
                L.append(f"  In {'all' if known == len(bad) else known} of them another column ({COLLECTOR}) does say a human made these frames.")
                L.append("  So the dataset isn't hiding it, but whoever goes by the intervention label alone takes a person's work for the robot's.")
            if known < len(bad):
                L.append("  Ask before calling it wrong: demonstrations recorded by a person often carry no such label.")
            L.append("  episodes " + ", ".join(str(r["episode"]) for r in bad[:40]) + (f" and {len(bad) - 40} more" if len(bad) > 40 else ""))
        else:
            L.append("The dataset's own label has a person in every episode where one was found.")
    L += ["", f"Why: {d['joints_with_steps']} of {d['joints']} joints sit on the fixed steps of a hand-moved device (a leader arm, a SpaceMouse). Learned software usually doesn't.", "It can be wrong: software that replays a person's recording, or that sends steps itself, looks like a person."]
    return _text([*L, *_planned_lines(d), *_nothing_new_lines(d), *_missing_lines(d), *delivery_lines(d)])
