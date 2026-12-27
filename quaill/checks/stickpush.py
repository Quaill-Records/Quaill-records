"""Does a command topic start when a stick is pushed, in the direction it is pushed, and stay still otherwise?

This needs no exact numbers, so it survives what stickfed.py does not: acceleration limits, smoothing, tank steering, a
speed button, a keyboard or D-pad that only knows full speed, noise, and a teleop node on its own timer.

Three things must hold together: the topic moves only around pushes; most pushes start it, never before the push; and
the direction of the command goes with the direction of the stick. A person copying the robot pushes after it moved. A
trigger that lets the robot drive itself is only ever pushed one way.

`repeats` is the other way round: stick messages that hold the numbers of commands already sent.
"""
from __future__ import annotations

import bisect
import math
import random
from collections import Counter

from .stickfed import MOVES, STICK_OLD_NS, fed_stretches
from .trace import NS, Trace

PUSHED = 0.08  # of full travel away from rest: a real push gets at least this far
OFF_REST = 0.02  # and begins here
JOIN_NS = NS // 4
ALONE_NS = NS // 2  # nothing pushed this long before: the start can be seen
START_NS = NS // 2  # a push must start the topic within this time
EARLY_NS = NS // 200
TAIL_NS = 2 * NS  # smoothing and ramps run on after release
ONLY = 0.95
STARTS = 0.7
AGREE = 0.9
MIN_PUSHES = 5
EACH_WAY = 2
WAYS_LUCK = 0.01
MANY_WAYS = 15  # one-way stretches, all agreeing, when there were fewer pushes than that
CLEAR = 0.15  # far enough from rest to have a direction
LATE_NS = NS // 10  # the command follows a little later
MIN_SPOTS = 5  # stick positions held still
MAP_LEFT = 0.05
MAP_LUCK = 0.01
SHUFFLES = 400
BUSY = 0.7  # a stick pushed more than this part of the log explains anything


def _rest(stick) -> list[float]:
    """where each axis is most of the time (some triggers rest at 1)"""
    return [Counter(round(a[k], 2) for _, a in stick).most_common(1)[0][0] for k in range(len(stick[0][1]))]


def pushes(stick) -> list[tuple[int, int]]:
    """(start, end) of every time the stick was away from rest"""
    width = len(stick[0][1])
    if any(len(a) != width for _, a in stick):
        return []
    rest = _rest(stick)
    raw: list[list] = []
    down = False
    for i, (t, a) in enumerate(stick):
        off = tuple(x - r for x, r in zip(a, rest))
        if any(abs(x) > OFF_REST for x in off):
            if not down and not (raw and t - raw[-1][1] < JOIN_NS):
                raw.append([t, t, []])
            down = True
            raw[-1][2].append(off)
            raw[-1][1] = stick[i + 1][0] if i + 1 < len(stick) and stick[i + 1][0] - t < STICK_OLD_NS else t
        else:
            down = False
    return [(a, b) for a, b, p in raw if any(abs(x) > PUSHED for v in p for x in v)]


def _one_way(stick, rest, ax: int, other: int | None, sign: int) -> list[tuple[int, int, bool]]:
    """(start, end, positive) for every stretch in which an axis, or two axes together (tank steering), points one way"""
    out: list[list] = []
    for t, a in stick:
        v = a[ax] - rest[ax] + (sign * (a[other] - rest[other]) if other is not None else 0.0)
        side = v > 0 if abs(v) > CLEAR else None
        if side is None:
            if out and out[-1][3]:
                out[-1][1], out[-1][3] = t, False
            continue
        if out and out[-1][3] and out[-1][2] == side:
            out[-1][1] = t
        else:
            if out and out[-1][3]:
                out[-1][1] = t
            out.append([t, t, side, True])
    return [(a, b, side) for a, b, side, _ in out if b - a >= NS // 5]


def _direction(stick, rest, mv) -> tuple[int, int] | None:
    """(one-way stretches compared, stretches that agree) for the axis and command number that go together best"""
    width = len(rest)
    live = [k for k in range(width) if max(abs(a[k] - rest[k]) for _, a in stick) > CLEAR][:6]
    ways = [(k, None, 1) for k in live] + [(k, m, sign) for n, k in enumerate(live) for m in live[n + 1 :] for sign in (1, -1)]
    times = [t for t, _ in mv]
    tops = [max(abs(c[k]) for _, c in mv) for k in range(6)]
    tried = 2 * len(ways) * sum(x > MOVES for x in tops)
    best = None
    for ax, other, sign in ways:
        parts = _one_way(stick, rest, ax, other, sign)
        for comp in range(6):
            if tops[comp] <= MOVES:
                continue
            n = up = same = 0
            for a, b, side in parts:
                i, j = bisect.bisect_left(times, a + LATE_NS), bisect.bisect_right(times, b + LATE_NS)
                v = sum(c[comp] for _, c in mv[i:j]) / (j - i) if i < j else 0.0
                if abs(v) > 0.1 * tops[comp]:
                    n, up, same = n + 1, up + side, same + (side == (v > 0))
            agree = max(same, n - same)
            if n >= (MIN_PUSHES if other is None else 2 * MIN_PUSHES) and min(up, n - up) >= EACH_WAY and agree >= AGREE * n and (best is None or (agree / n, n) > (best[1] / best[0], best[0])):
                best = (n, agree)
    # With few pushes, one of the many pairs tried agrees by luck.
    if best and tried * sum(math.comb(best[0], k) for k in range(best[1], best[0] + 1)) / 2 ** best[0] > WAYS_LUCK:
        return None
    return best


def _spots(stick, rest, cmds) -> list[tuple[tuple, tuple]]:
    """(position, command) for every time the stick was held still"""
    spots: list[tuple[tuple, tuple]] = []
    times = [t for t, _ in cmds]
    held, since = None, 0
    for t, a in [*stick, (stick[-1][0] + NS, None)]:
        now = tuple(round(x - q, 1) for x, q in zip(a, rest)) if a else None
        if now == held:
            continue
        if held and any(abs(x) > CLEAR for x in held) and t - since >= LATE_NS + NS // 20:
            part = [c for _, c in cmds[bisect.bisect_left(times, since + LATE_NS) : bisect.bisect_right(times, t)]]
            if part:
                spots.append((held, tuple(sorted(x)[len(part) // 2] for x in zip(*part))))
        held, since = now, t
    return spots


def _totals(stick, rest, cmds, ps) -> list[tuple[tuple, tuple]]:
    """(stick, command) added up over each push. Smoothing, limits and delays spread a push out but hardly change its total."""
    out = []
    at, times = [t for t, _ in stick], [t for t, _ in cmds]

    def total(rows, i, j, end, zero):
        return tuple(sum((rows[k][1][q] - zero[q]) * (min(end, rows[k + 1][0] if k + 1 < len(rows) else end) - rows[k][0]) for k in range(i, j)) / NS for q in range(len(zero)))

    for k, (a, b) in enumerate(ps):
        end = min(b + TAIL_NS, ps[k + 1][0] if k + 1 < len(ps) else b + TAIL_NS)
        i, j = bisect.bisect_left(at, a), bisect.bisect_left(at, b)
        m, n = bisect.bisect_left(times, a), bisect.bisect_left(times, end)
        if i < j and m < n:
            out.append((total(stick, i, j, b, rest), total(cmds, m, n, end, (0.0,) * 6)))
    return out


def _ways(rows):
    """the same with only the direction of each kept: a speed button changes how strong a push is, not where it points"""
    out = []
    top = [max(abs(c[k]) for _, c in rows) or 1.0 for k in range(6)] if rows else []
    for p, c in rows:
        c = tuple(x / t for x, t in zip(c, top))
        a, b = math.hypot(*p), math.hypot(*c)
        if a and b:
            out.append((tuple(x / a for x in p), tuple(x / b for x in c)))
    return out


def _steers(stick, rest, cmds, ps) -> tuple[int, int] | None:
    """(positions compared, positions explained): for a few short taps. Is the command the same mix of the stick's axes
    every time? A trigger that lets the robot drive itself is held in one position and says nothing about the command."""
    whole = _totals(stick, rest, cmds, ps)
    return _mix(_spots(stick, rest, cmds), len(rest)) or _mix(whole, len(rest)) or _mix(_ways(whole), len(rest))


def _mix(spots, width: int) -> tuple[int, int] | None:
    """Does one fixed mix explain them all? Shuffling the commands among the positions shows how easily chance does as well."""
    if len(spots) < MIN_SPOTS:
        return None
    most = max(abs(x) for p, _ in spots for x in p)
    spots = [(tuple(x / most for x in p), c) for p, c in spots]
    spots = spots[:: len(spots) // 40 + 1]
    axes = [k for k in range(width) if any(abs(p[k]) > CLEAR for p, _ in spots)]
    comps = [k for k in range(6) if any(abs(c[k]) > MOVES for _, c in spots)]
    if not 2 <= len(axes) <= 3 or len(comps) < 2:
        return None
    if min(len({p[k] > 0 for p, _ in spots if abs(p[k]) > CLEAR}) for k in axes) < 2:
        return None  # an axis only ever pushed one way
    A = [[p[k] for k in axes] for p, _ in spots]
    top = [max(abs(c[k]) for _, c in spots) for k in comps]
    B = [[c[k] / x for k, x in zip(comps, top)] for _, c in spots]
    left = _left_over(A, B)
    if left is None or left > MAP_LEFT:
        return None
    r = random.Random(1)
    luck = 0
    for _ in range(SHUFFLES):
        C = B[:]
        r.shuffle(C)
        luck += (_left_over(A, C) or 0.0) <= 1.2 * left + 1e-4
    return (len(spots), len(spots)) if luck <= MAP_LUCK * SHUFFLES else None


def _left_over(A, B) -> float | None:
    """share of B that no fixed mix of A's columns explains (least squares)"""
    n = len(A[0])
    M = [[sum(a[i] * a[j] for a in A) for j in range(n)] + [sum(a[i] * b[k] for a, b in zip(A, B)) for k in range(len(B[0]))] for i in range(n)]
    for i in range(n):
        q = max(range(i, n), key=lambda x: abs(M[x][i]))
        M[i], M[q] = M[q], M[i]
        if abs(M[i][i]) < 1e-6:
            return None
        M[i] = [x / M[i][i] for x in M[i]]
        for j in range(n):
            if j != i:
                M[j] = [x - M[j][i] * y for x, y in zip(M[j], M[i])]
    total = sum(x * x for b in B for x in b)
    return sum((x - sum(M[i][n + k] * a[i] for i in range(n))) ** 2 for a, b in zip(A, B) for k, x in enumerate(b)) / total if total else None


def pushed_topics(stick, tr: Trace) -> dict[str, tuple[int, int, int, int]]:
    """command topic -> (pushes seen from their start, pushes that started it, one-way stretches, agreeing)"""
    if len(stick) < 2:
        return {}
    ps = pushes(stick)
    if len(ps) < 2 or sum(b - a for a, b in ps) > BUSY * (stick[-1][0] - stick[0][0]):
        return {}
    starts = [a for a, _ in ps]
    out = {}
    for topic, cmds in sorted(tr.all.items()):
        mv = [(t, c) for t, c in cmds if any(abs(x) > MOVES for x in c)]
        if len(mv) < MIN_PUSHES:
            continue
        times = [t for t, _ in mv]
        inside = 0
        for t in times:
            i = bisect.bisect_right(starts, t + EARLY_NS) - 1
            inside += i >= 0 and t <= ps[i][1] + TAIL_NS
        if inside < ONLY * len(mv):
            continue
        begins = [t for k, t in enumerate(times) if k == 0 or t - times[k - 1] > 3 * NS // 10]
        fair = 0
        for t in begins:  # a movement that starts while the stick is at rest was not started by it
            i = bisect.bisect_right(starts, t + EARLY_NS) - 1
            fair += i >= 0 and t <= max(ps[i][1], ps[i][0] + START_NS)
        if fair < ONLY * len(begins):
            continue
        seen = began = 0
        for k, (a, b) in enumerate(ps):
            i = bisect.bisect_left(times, a - EARLY_NS)
            if k and a - ps[k - 1][1] < ALONE_NS or i and times[i - 1] > a - NS // 10:
                continue  # still running from the push before
            seen += 1
            began += i < len(times) and times[i] <= a + START_NS
        if seen < 2 or began < STARTS * seen:
            continue
        d = _direction(stick, _rest(stick), mv) or _steers(stick, _rest(stick), cmds, ps)
        if d and (seen >= MIN_PUSHES - 1 or d[0] >= MANY_WAYS and d[1] == d[0]):
            out[topic] = (seen, began, *d)
    return out


def pushed(stick, tr: Trace, spans) -> tuple[str, tuple[int, int, int, int], list[tuple[int, int, int]]] | None:
    """(topic, counts, stretches in `spans`) for the topic nearest this joystick, or None"""
    rows = pushed_topics(stick, tr)
    if not rows:
        return None
    topic = min(rows, key=lambda t: (t == tr.sink, -rows[t][1], len(tr.all[t]), t))
    cuts = fed_stretches(tr, topic, spans, different=1)
    return (topic, rows[topic], cuts) if cuts else None


def repeats(stick, tr: Trace) -> tuple[str, float, float] | None:
    """(command topic, seconds, share): the stick's positions are the numbers of commands sent this long BEFORE.
    A hand cannot do that. Software showing the robot's command as a joystick does, and so does a joystick recording
    whose clock is late or whose times were changed."""
    best = None
    for ax in range(len(stick[0][1]) if stick else 0):
        if any(len(a) <= ax for _, a in stick):
            return None
        sticks = _changes((t, a[ax]) for t, a in stick)
        top = max(abs(v) for _, v in sticks)
        if top < 0.1:
            continue
        for topic, cmds in sorted(tr.all.items()):
            for comp in range(6):
                sent = _changes((t, c[comp]) for t, c in cmds)
                reach = max(abs(v) for _, v in sent)
                if reach <= MOVES:
                    continue
                for sign in (1, -1):
                    want = [(t, sign * v / top * reach) for t, v in sticks]
                    # each stick position among the commands, or (stick faster than the commands) each command among the positions
                    for a, b, way in ((want, sent, 1), (sent, want, -1)):
                        hit = _lag(a, b, way, 0.004 * reach, reach)
                        if hit and (best is None or hit[1] > best[2]):
                            best = (topic, *hit)
    return best


def _changes(items) -> list[tuple[int, float]]:
    out: list[tuple[int, float]] = []
    for t, v in items:
        if not out or v != out[-1][1]:
            out.append((t, v))
    return out


def _lag(a, b, way: int, tol: float, top: float) -> tuple[float, float] | None:
    """(seconds, share): how much later the stick holds the same numbers, when most agree on one delay"""
    inner = [(t, v) for t, v in a if 0.1 * top < abs(v) < 0.95 * top]
    if len(inner) < 30:
        return None
    inner = inner[:: len(inner) // 1000 + 1]
    times = [t for t, _ in b]
    lags: Counter = Counter()
    for t, v in inner:
        i, j = bisect.bisect_left(times, t - NS // 2), bisect.bisect_right(times, t + NS // 2)
        for k in {way * (t - times[k]) // 5_000_000 for k in range(i, j) if abs(b[k][1] - v) <= tol}:
            lags[k] += 1
    if not lags:
        return None
    k = max(sorted(lags), key=lambda x: sum(lags[x + d] for d in (-2, -1, 0, 1, 2)))
    share = min(1.0, sum(lags[k + d] for d in (-2, -1, 0, 1, 2)) / len(inner))
    return (k * 0.005, share) if k >= 4 and share >= 0.6 else None
