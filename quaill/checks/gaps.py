"""Are readings missing from a robot arm's recording? Whether the camera lost the same moments, the arm can't show; the video can.

Many datasets don't store when a frame was taken: their time column is the frame number divided by the frame rate, so a lost frame or a
loop that ran late can't be seen in it. The arm shows it instead. When time is missing between two frames, every joint makes a step of two
or more times its size at once, for one frame, and moves on as before. A real arm can't speed up and slow down again that fast.
One such step proves nothing. The answer goes by how often they happen, or by a fixed rhythm: a robot that waits for its model every N frames.
"""
from __future__ import annotations

import math

from ..older import sumprod
from .stretched import stretched

MOVING, ALIKE, EVEN = 1.0, 0.9, 0.7  # the steps before and after: big enough, in the same direction, of about the same size
TIMES, SAME_WAY, STANDS_OUT = 1.7, 0.985, 1.45  # the step between them: how much bigger, how parallel, and against the two on each side
ENOUGH, FEW, RATE = 150, 8, 0.015  # frames where a gap could be seen; double steps; double steps per such frame
RHYTHMS = range(5, 101)
STILL = 0.005  # a frame this close to the one before repeats it, whatever was added in the last digits
STUCK = 0.05  # say so from this share of repeated readings on
BLOCK = 30  # episodes judged together


def _steps(states):
    """one episode: each step in units of the joint's usual one, its size, and whether a joint moved several of its smallest steps in it"""
    if len(states) < 12:
        return [], [], []
    steps = [[b - a for a, b in zip(p, q)] for p, q in zip(states, states[1:])]
    scale = []
    for x in zip(*steps):
        m = math.fsum(x) / len(x)
        scale.append(math.sqrt(math.fsum((v - m) ** 2 for v in x) / len(x)))
    use = [j for j, s in enumerate(scale) if s > 1e-9]
    if len(use) < 3:
        return [], [], []
    v = [[x[j] / scale[j] for j in use] for x in steps]
    finest = [min(abs(x[j]) for x in steps if abs(x[j]) > 1e-9) for j in use]
    size = [math.hypot(*x) for x in v]
    return v, [x if x > STILL else 0.0 for x in size], [any(abs(x[j]) >= 4 * q for j, q in zip(use, finest)) for x in steps]


def stuck_readings(size, clear) -> tuple[int, int]:
    """(frames that repeat every joint to the last digit while the arm is moving fast, frames with a new reading while it is)"""
    fast = lambda t: size[t] > MOVING and clear[t]  # a coarse encoder also repeats itself, but it moves one step at a time
    stuck = sum(not size[t] and fast(t - 1) and fast(t + 1) for t in range(1, len(size) - 1))
    return stuck, sum(map(fast, range(len(size))))


def double_steps(states, steps=None) -> tuple[list[tuple[int, float]], int]:
    """one episode. [(frame before the missing time, how many times the usual step)], and the number of frames where one could be seen"""
    v, size, _ = steps or _steps(states)
    found, seen = [], 0
    for t in range(2, len(v) - 2):
        la, lb = size[t - 1], size[t + 1]
        if not (la and lb) or min(la, lb) <= EVEN * max(la, lb):
            continue
        a, b, m = v[t - 1], v[t + 1], v[t]
        if sumprod(a, b) <= ALIKE * la * lb:
            continue
        e = [(x + y) / 2 for x, y in zip(a, b)]
        le = math.hypot(*e)
        if le <= MOVING or sum(abs(x) > 0.25 for x in e) < 3:
            continue
        seen += 1
        dot = sumprod(m, e)
        if dot > TIMES * le * le and dot > SAME_WAY * le * size[t] and size[t] > STANDS_OUT * max(la, lb, size[t - 2], size[t + 2]) and all(size[max(0, t - 3) : t + 4]):  # a reading that got stuck catches up with a larger step: nothing is missing there
            found.append((t, dot / (le * le)))
    return found, seen


def rhythm(frames: list[int]) -> tuple[int, int] | None:
    """(N, how many of the frames are N apart), when that is no accident"""
    best, n = None, len(frames)
    for every in RHYTHMS:
        counts: dict[int, int] = {}
        for t in frames:
            counts[t % every] = counts.get(t % every, 0) + 1
        k = max(counts.values(), default=0)
        if k < 6 or k < n / 2:
            continue
        by_luck = [math.log(math.comb(n, i)) - i * math.log(every) + (n - i) * math.log1p(-1 / every) for i in range(k, n + 1)]  # logarithms: the numbers get too big and too small
        p, rare = every * len(RHYTHMS) * math.fsum(map(math.exp, by_luck)), by_luck[0]
        if p < 0.001 and (best is None or rare < best[2]):
            best = (every, k, rare)
    return best and best[:2]


def _at(sorted_values, q: float) -> float:
    """the value at q of 1, between two neighbours when it falls there"""
    x = q * (len(sorted_values) - 1)
    i = int(x)
    return sorted_values[i] + (x - i) * (sorted_values[min(i + 1, len(sorted_values) - 1)] - sorted_values[i])


def jumps_on_paper(runs) -> set[int]:
    """The columns that hold a rotation which jumps where the arm doesn't: a full turn (359 degrees, then 1), a rotation vector or a
    quaternion that changes sign (both signs are the same rotation), or roll and yaw that swap half a turn when the pitch is straight up."""
    out: set[int] = set()
    for r in runs:
        columns = list(zip(*r))
        step = [max((abs(b - a) for a, b in zip(c, c[1:])), default=0) for c in columns]
        for j, c in enumerate(columns):
            if step[j] < 0.9:  # the largest number of a rotation that changes sign is at least a half, so it jumps by one or more
                continue
            unit = math.pi if max(map(abs, c)) < 6.6 else 180.0
            if unit == 180 and step[j] < 160:
                continue
            for t, (a, b) in enumerate(zip(c, c[1:])):
                d = abs(b - a)
                if d < 0.9:
                    continue
                if abs(d - 2 * unit) < 0.1 * unit:
                    out.add(j)
                    if unit == 180:  # in degrees it's one angle; its neighbours may be ordinary joints
                        continue
                for width, length in ((3, unit), (4, 1.0)):
                    for first in range(max(0, j - width + 1), min(j, len(columns) - width) + 1):
                        x, y = r[t][first : first + width], r[t + 1][first : first + width]
                        sign = all(abs(math.hypot(*z) - length) < 0.05 * length for z in (x, y)) and math.hypot(*(p + q for p, q in zip(x, y))) < 0.12 * length
                        swap = width == 3 and sum(abs(abs(q - p) - unit) < 0.08 * unit for p, q in zip(x, y)) >= 2
                        if sign or swap:
                            out.update(range(first, first + width))
    return out


def leaps(runs) -> list[tuple[int, int, float]]:
    """runs: the episodes. [(episode, frame before it, how many times the fastest usual step)]: the arm is suddenly somewhere else and stays there"""
    runs = [(k, r) for k, r in enumerate(runs) if len(r) >= 60]
    if len(runs) < 3 or len({len(r[0]) for _, r in runs}) != 1:
        return []
    span = []
    for x in zip(*(p for _, r in runs for p in r)):
        x = sorted(x)
        span.append(_at(x, 0.99) - _at(x, 0.01))
    use = [j for j, w in enumerate(span) if w > 1e-6]
    if len(use) < 3:
        return []
    runs = [(k, [[p[j] / span[j] for j in use] for p in r]) for k, r in runs]
    sizes = [[math.dist(p, q) for p, q in zip(r, r[1:])] for _, r in runs]
    top = sorted((s for z in sizes for s in z), reverse=True)
    fast = top[max(5, len(top) // 1000)]  # the fastest steps, without the few odd ones
    middle = lambda rows: [(x[1] + x[2]) / 2 for x in map(sorted, zip(*rows))]  # of four
    out = []
    for (k, r), z in zip(runs, sizes):
        for t in range(4, len(z) - 4):
            if z[t] <= 2 * fast or z[t] <= 4 * max(*z[t - 4 : t], *z[t + 1 : t + 5]):
                continue
            m = [b - a for a, b in zip(r[t], r[t + 1])]
            stays = [b - a for a, b in zip(middle(r[t - 3 : t + 1]), middle(r[t + 1 : t + 5]))]
            if sumprod(m, stays) > 0.7 * sumprod(m, m) and sum(abs(x) > 0.15 * max(map(abs, m)) for x in m) >= 2:
                out.append((k, t, z[t] / fast if fast else math.inf))
    return out


def missing_time(states, episodes) -> dict | None:
    """None: no measured positions. "answer": "missing", "none found" or "can't tell".
    Judged BLOCK episodes at a time, so that a bad day doesn't drown in a large dataset."""
    if not any(states):
        return None
    runs, names, i, seen = [], [], 0, {}
    while i < len(states):
        k = i
        while k < len(states) and episodes[k] == episodes[i] and len(states[k]) == len(states[i]):
            k += 1
        if states[i]:  # none: a value there wasn't a number
            runs.append(states[i:k])
            names.append((episodes[i], seen.get(episodes[i], 0)))  # an episode with such a hole comes in several pieces: (episode, the frame a piece starts at)
        seen[episodes[i]] = seen.get(episodes[i], 0) + k - i
        i = max(k, i + 1)
    turning = jumps_on_paper(runs)
    if turning:
        runs = [[[x for j, x in enumerate(p) if j not in turning] for p in r] for r in runs]
    each, stuck, fresh = [], 0, 0
    for e, r in zip(names, runs):
        if len(r) >= 40:
            s = _steps(r)
            a, b = stuck_readings(*s[1:])
            stuck, fresh = stuck + a, fresh + b
            twice, clear = double_steps(r, s)
            each.append((e, [(e[1] + t, x) for t, x in twice], clear))
    total, bad, blocks = sum(n for _, _, n in each), [], [each[i : i + BLOCK] for i in range(0, len(each), BLOCK)]
    if len(blocks) > 1 and len(blocks[-1]) < BLOCK / 2:
        blocks[-2:] = [blocks[-2] + blocks[-1]]
    for b in blocks:
        hits, seen = [t for _, h, _ in b for t, _ in h], sum(n for _, _, n in b)
        if seen >= ENOUGH and len(hits) >= FEW and (len(hits) >= RATE * seen or rhythm(hits)):
            bad.append(b)
    all_hits = [t for _, h, _ in each for t, _ in h]
    beat = rhythm(all_hits) if len(all_hits) >= FEW else None
    if beat and not bad and total >= ENOUGH:
        bad = blocks
    chosen = [x for b in bad for x in b]
    hits = [t for _, h, _ in chosen for t, _ in h]
    if bad:
        beat = rhythm(hits)
    old = stuck / (stuck + fresh) if stuck >= 20 else 0.0
    answer = "can't tell" if total < ENOUGH or (old >= STUCK and not bad) else "missing" if bad else "none found"
    made_up = (stretched([p for r in runs for p in r], [k for k, r in enumerate(runs) for _ in r]) or {}).get("every", 0)
    if made_up and not bad:
        answer = "can't tell"  # made-up readings smooth a double step away
    where: dict = {}
    for (e, _), h, _ in chosen if bad else each:
        if h:
            where.setdefault(e, []).extend(t for t, _ in h)
    count = lambda of: len({e for (e, _), *_ in of})
    return {"stretched": made_up, "answer": answer, "double_steps": len(hits) if bad else len(all_hits), "visible": sum(n for _, _, n in chosen) if bad else total, "among": count(chosen if bad else each), "of": count(each), "every": beat and beat[0], "on_the_beat": beat and beat[1],
            "episodes": where, "stuck": old, "leaps": [(names[k][0], names[k][1] + t) for k, t, _ in leaps(runs)]}
