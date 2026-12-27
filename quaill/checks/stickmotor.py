"""Robots without a drive command: the joystick's numbers go straight to each motor, in a message type of the robot's own.

stickfed.py knows Twist and Ackermann commands. A robot built by a team often has neither: a node mixes two stick axes and
sends one number to the left track and one to the right. Any small message in the log is tried here, whatever its type or
name: is one of its numbers the same straight mix of one or two stick axes, over many positions, to 2% of its range, and
no longer when the stick is moved in time? A sensor that merely reacts to the driving does not repeat a stick that exactly.

A topic that only repeats one axis as it is may be a second copy of the joystick, so it is named but not called driving,
unless something else commanded through it too. Not seen: curved or smoothed sticks, speed settings changed often, buttons.
"""
from __future__ import annotations

import bisect
from collections import Counter

from .stickfed import DELAYS, MIN_TAP, MOVES, REST, SAME, SHIFTS, STICK_OLD_NS, TAP_GAP_NS
from .trace import NS

MAX_BYTES = 512
MAX_NUMBERS = 16  # in one message
MIN_PLACES = 30  # different stick positions that could be compared
SHARE = 0.85  # of them on the straight mix
LIFT = 0.35  # better than with the stick moved in time by this much
MOST = 1500  # positions used for learning
# measured or bookkeeping messages: they don't command a motor
NOT_MOTORS = ("sensor_msgs/", "nav_msgs/", "tf2_msgs/", "tf/", "diagnostic_msgs/", "rosgraph_msgs/", "rcl_interfaces/", "geometry_msgs/", "visualization_msgs/", "builtin_interfaces/", "quaill")


def may_be_motor(encoding: str, schema_name: str | None, data: bytes) -> bool:
    return encoding != "json" and bool(schema_name) and len(data) <= MAX_BYTES and not schema_name.startswith(NOT_MOTORS)


def _numbers(o, out: list, depth: int = 0) -> list:
    if isinstance(o, dict):
        for k, v in o.items():
            if k not in ("header", "stamp") and depth < 4:
                _numbers(v, out, depth + 1)
    elif isinstance(o, (list, tuple)):
        for v in o[: MAX_NUMBERS + 1] if depth < 4 else ():
            _numbers(v, out, depth + 1)
    elif isinstance(o, (int, float)) and not isinstance(o, bool):
        out.append(float(o))
    return out


def motor_topics(messages, time_of, skip) -> dict[str, list]:
    """topic -> [(time, numbers)] for every small message that nobody else here reads"""
    out: dict[str, list] = {}
    bad = set()
    for m in messages:
        if m.data is None or m.topic in bad or m.topic.startswith("/quaill/") or not may_be_motor(m.encoding, m.schema_name, m.data) or skip(m):
            continue
        try:
            v = tuple(_numbers(m.body(), []))
        except Exception:
            v = ()
        rows = out.setdefault(m.topic, [])
        if not 0 < len(v) <= MAX_NUMBERS or (rows and len(rows[0][1]) != len(v)) or any(x != x or abs(x) == float("inf") for x in v):
            bad.add(m.topic)
            out.pop(m.topic, None)
            continue
        rows.append((time_of(m), v))
    return {k: sorted(v) for k, v in out.items() if len(v) >= MIN_PLACES}


def _solve(pts, i, j):
    """command = g x axis i + h x axis j, by least squares; j None: one axis"""
    aa = sum(a[i] * a[i] for a, _ in pts)
    ac = sum(a[i] * c for a, c in pts)
    if j is None:
        return (ac / aa, 0.0) if aa > 1e-9 else None
    bb, ab, bc = sum(a[j] * a[j] for a, _ in pts), sum(a[i] * a[j] for a, _ in pts), sum(a[j] * c for a, c in pts)
    d = aa * bb - ab * ab
    return ((ac * bb - bc * ab) / d, (bc * aa - ac * ab) / d) if d > 1e-6 * max(aa * bb, 1e-9) else None


def _fit(pts, i, j, room):
    g = _solve(pts, i, j)
    for _ in range(3):  # late commands pull the first guess away; keep the nearer half, then those that fit
        if g is None:
            return 0.0, None
        off = sorted((abs(g[0] * a[i] + (g[1] * a[j] if j is not None else 0) - c), k) for k, (a, c) in enumerate(pts))
        g = _solve([pts[k] for _, k in off[: max(len(pts) * 3 // 4, 8)]], i, j)
    if g is None:
        return 0.0, None
    return sum(abs(g[0] * a[i] + (g[1] * a[j] if j is not None else 0) - c) <= room for a, c in pts) / len(pts), g


def _places(stick, times, cmds, n, shift):
    out, last = [], None
    for t, c in cmds:
        i = bisect.bisect_right(times, t - shift) - 1
        if i < 0 or t - shift - times[i] > STICK_OLD_NS:
            continue
        a = stick[i][1]
        p = (a, c[n])
        if p != last and any(abs(x) > REST for x in a):
            out.append(p)
        last = p
    return out if len(out) <= MOST else out[:: len(out) // MOST + 1]


def _score(pts, i, j, g, room):
    return sum(abs(g[0] * a[i] + (g[1] * a[j] if j is not None else 0) - c) <= room for a, c in pts) / len(pts) if pts else 0.0


def motors(stick, topics) -> list[dict]:
    """[{topic, share, moved, spans: [(a, b, n)], plain}] for the topics with a number that is a mix of this stick's axes. plain: it only
    repeats one axis and nothing else used it."""
    if len(stick) < MIN_PLACES or len({len(a) for _, a in stick}) != 1:
        return []
    width = len(stick[0][1])
    rest = [Counter(a[k] for _, a in stick).most_common(1)[0][0] for k in range(width)]
    stick = [(t, tuple(x - r for x, r in zip(a, rest))) for t, a in stick]
    axes = [k for k in range(width) if len({a[k] for _, a in stick}) >= 5][:8]
    times = [t for t, _ in stick]
    out = []
    for topic, cmds in sorted(topics.items()):
        best = None
        for n in range(len(cmds[0][1])):
            vals = [c[n] for _, c in cmds]
            pts0 = _places(stick, times, cmds, n, 0)
            if len({a for a, _ in pts0}) < MIN_PLACES or len({c for _, c in pts0}) < MIN_PLACES // 3:
                continue
            span = max(c for _, c in pts0) - min(c for _, c in pts0)
            if span <= MOVES:
                continue
            room, few = SAME * span, pts0[:: max(1, len(pts0) // 200)]
            tries = [(i, None) for i in axes] + [(i, j) for x, i in enumerate(axes) for j in axes[x + 1 :]]
            for i, j in sorted(tries, key=lambda q: -_fit(few, *q, room * 2)[0])[:2]:
                for d in DELAYS:
                    pts = _places(stick, times, cmds, n, d) if d else pts0
                    share, g = _fit(pts, i, j, room)
                    if g is None or share < SHARE:
                        continue
                    if j is not None and min(abs(g[0]) * max(abs(a[i]) for a, _ in pts), abs(g[1]) * max(abs(a[j]) for a, _ in pts)) < 2 * room:
                        continue  # the second axis adds nothing
                    moved = max(_score(_places(stick, times, cmds, n, d + s), i, j, g, room) for s in SHIFTS)
                    if share - moved >= LIFT and (best is None or share > best[0] + 0.02):
                        best = (share, moved, n, i, j, g, d, room)
                    break
            del vals
        if not best:
            continue
        share, moved, n, i, j, g, d, room = best
        hers, others = [], 0
        for t, c in cmds:
            k = bisect.bisect_right(times, t - d) - 1
            a = stick[k][1] if k >= 0 and t - d - times[k] <= STICK_OLD_NS else None
            if abs(c[n]) <= room:
                continue
            if a and any(abs(a[x]) > REST for x in (i, j) if x is not None) and abs(g[0] * a[i] + (g[1] * a[j] if j is not None else 0) - c[n]) <= 2 * room:
                hers.append(t)
            else:
                others += 1
        runs: list[list[int]] = []
        for t in hers:
            if runs and t - runs[-1][1] <= TAP_GAP_NS:
                runs[-1][1], runs[-1][2] = t, runs[-1][2] + 1
            else:
                runs.append([t, t, 1])
        spans = [(a, b, k) for a, b, k in runs if k >= MIN_TAP]
        if spans:
            out.append({"topic": topic, "share": share, "moved": moved, "spans": spans, "plain": j is None and abs(abs(g[0]) - 1) < 0.01 and others < 0.05 * len(hers), "mixed": j is not None})
    return out


def stick_moved(stick) -> list[tuple[int, int]]:
    """when somebody was at the stick: an axis well away from where it rests"""
    if not stick or len({len(a) for _, a in stick}) != 1:
        return []
    rest = Counter(a for _, a in stick).most_common(1)[0][0]
    runs: list[list[int]] = []
    for t, a in stick:
        if any(abs(x - y) > 0.1 for x, y in zip(a, rest)):
            if runs and t - runs[-1][1] <= 2 * NS:
                runs[-1][1] = t
            else:
                runs.append([t, t])
    return [(a, b) for a, b in runs if b > a]
