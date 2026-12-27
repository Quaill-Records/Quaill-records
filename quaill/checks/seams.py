"""Was the motion planned in pieces of a fixed length?

Most learned robot policies work out many steps at once, send them, and then work out the next piece. Where two pieces meet, the
commands jolt, so there is a small jolt every N messages, always the same N. A hand has no such beat, whatever it holds: a
joystick, a second arm, a VR controller. So a beat shows that software made the motion, and where it stops, something else did.

A recorder that loses or repeats a message at a fixed interval makes jolts as well. But a mistake in time leaves the arm on its path,
only earlier or later, and a new plan pushes it off its path. So the beat must also be there in the part of each jolt that leaves
the path (`leaves_path`).

No beat shows nothing: some policies blend their pieces or plan one step at a time, and ordinary planners have none. A device
that is slower than the robot, with the steps in between filled in, has a beat as well; no hand controller is slower than
MIN_S, so shorter beats are not reported. And whoever knows this can put a beat into a file or smooth it away.

In each short piece of the log the place of the jolts is learned on one half and has to hold on the other, so trying many N finds
nothing by luck, and a beat that starts anew after somebody took over still counts.
"""
from __future__ import annotations

import math
from itertools import accumulate, pairwise
from statistics import median

LOW, HIGH = 6, 120  # messages in one planned piece
SHORTEST = 2
PART = 0.5  # of the best score: then the shorter beat is the real one
MIN_S, MAX_S = 0.2, 10.0  # seconds in one planned piece
SURE = 5.5  # the highest over recordings of people is 4.1
BEATS = 3  # in each half of a piece of log
FEWEST = 60
CLEAR = 0.3  # of the largest difference possible, before anything is said about when
BEND = 5
MISSED = 3  # messages in one hiccup
NEAR = 15  # messages: a jolt is large compared with those around it
OFF_PATH = 0.2  # of the jolt. Learned policies 0.35 in the middle, people with a hiccup in the recording 0.04
OR_SOME, TIMES = 0.05, 25.0  # or less, on a smooth robot where it is that many times more than at other messages
JOINTS = 3  # fewer have no room beside their path
MOST = 40000


def _ranks(v) -> list[float]:
    order = sorted(range(len(v)), key=v.__getitem__)
    out = [0.0] * len(v)
    for r, i in enumerate(order):
        out[i] = float(r)
    return out


def _speeds(rows) -> list[list[float]]:
    """per joint, the change at each step, in its own usual size; joints that stand still are left out"""
    out = []
    for col in zip(*rows):
        d = [y - x for x, y in zip(col, col[1:])]
        mean = sum(d) / len(d)
        s = median(map(abs, d)) + 0.05 * math.sqrt(sum((x - mean) ** 2 for x in d) / len(d))
        if s > 0:
            out.append([x / s for x in d])
    return out


def _against_near(a2) -> list[float]:
    """each value's rank against those of the messages around it: one wild message can't make a beat"""
    n = len(a2)
    top = max(1, n - 1)
    r = [x / top for x in _ranks(a2)]
    k = min(NEAR, n - 1)
    pad = r[k:0:-1] + r + r[-2 : -k - 2 : -1]
    total = sum(pad[: 2 * k + 1])
    out = []
    for i in range(n):
        out.append(r[i] - total / (2 * k + 1))
        if i + 1 < n:
            total += pad[i + 2 * k + 1] - pad[i]
    return out


def jolts(rows) -> list[float]:
    """how sudden the change of speed is at each message"""
    if len(rows) < 10:
        return []
    a2 = [0.0] * (len(rows) - 2)
    for d in _speeds(rows):
        for i, (x, y) in enumerate(zip(d, d[1:])):
            a2[i] += (y - x) ** 2
    return _against_near(a2)


def _less(a, u, most: float = math.inf):
    """a without its part along u, or without `most` times u"""
    size = sum(x * x for x in u)
    k = sum(x * y for x, y in zip(a, u)) / size if size > 1e-20 else 0.0
    k = max(-most, min(most, k))
    return [x - k * y for x, y in zip(a, u)]


def off_path(rows) -> list[float]:
    """how much of the jolt at each message leaves the path: what is neither along it nor a few messages' worth of the way it bends.
    A lost message skips a little of a bend; all of a turn at one message is a corner, and those are planned"""
    d = _speeds(rows) if len(rows) >= 10 else []
    if len(d) < JOINTS:
        return []
    m = len(d[0]) - 1
    before, after = [], []
    for v in d:
        c = [0.0, *accumulate([v[0]] * BEND + v + [v[-1]] * (BEND + 1))]
        before.append([c[i + BEND] - c[i] for i in range(m)])
        after.append([c[i + 2 * BEND + 2] - c[i + BEND + 2] for i in range(m)])
    out = []
    for i in range(m):
        u0, w = [x[i] for x in before], [x[i] for x in after]
        u = [x + y for x, y in zip(u0, w)]
        a = _less([v[i + 1] - v[i] for v in d], u)
        out.append(sum(x * x for x in _less(a, _less([(y - x) / BEND for x, y in zip(u0, w)], u), MISSED / (BEND + 1))))
    return out


def leaves_path(runs, js, n: int) -> tuple[float, float]:
    """(what part of the beat's jolts leaves the path, how many times farther off it they are than the others). runs: positions, js: their jolts"""
    half, seen = n * max(BEATS, -(-30 // n)), []
    for rows, j in zip(runs, js):
        o = off_path(rows)
        if not o:
            continue
        whole = [sum((y - x) ** 2 for x, y in zip(a, b)) for a, b in pairwise(zip(*_speeds(rows)))]
        for a in range(0, len(o) - half + 1, half):
            w = j[a : a + half]
            q = max(range(n), key=lambda i: sum(w[i::n]))
            for v in (o, whole):
                seen.append((median(v[a + q : a + half : n]), median(x for i, x in enumerate(v[a : a + half]) if i % n != q)))
    if not seen:
        return 0.0, 0.0
    (on, off), (all_on, all_off) = ([median(x) for x in zip(*seen[k::2])] for k in (0, 1))
    return (on - off) / max(all_on - all_off, 1e-12), on / max(off, 1e-12)


def _score(runs, var, n: int) -> float | None:
    """(messages in a piece, how sure) for the spacing that holds best; about 0 to 3 is chance. runs: the jolts of each unbroken recording"""
    k = max(BEATS, -(-30 // n))
    half, total, count, pieces = n * k, 0.0, 0, 0
    for j, v in zip(runs, var):
        if v <= 0:
            continue
        for a in range(0, len(j) - 2 * half + 1, half):
            w, x = j[a : a + half], j[a + half : a + 2 * half]
            p, q = [sum(w[i::n]) for i in range(n)], [sum(x[i::n]) for i in range(n)]
            total += (q[p.index(max(p))] + p[q.index(max(q))]) / math.sqrt(k * v)
            count += 2
            pieces += 1
    return total / math.sqrt(1.6 * count) if pieces >= 4 else None  # the two directions share their data


def _without(j, n: int) -> list[float]:
    """the jolts without what repeats every n messages"""
    out, size = [], 10 * n
    for a in range(0, len(j), size):
        w = j[a : a + size]
        mean = [sum(x) / len(x) for i in range(min(n, len(w))) for x in [w[i::n]]]
        out += [x - mean[i % n] for i, x in enumerate(w)]
    return out


def beat(runs, shortest: int, high: int = HIGH) -> tuple[int, float] | None:
    """(messages in a piece, how sure) for the spacing that holds best, at least `shortest`; about 0 to 3 is chance. runs: the jolts of
    each unbroken recording. A shorter beat (a slow device, filled in) also shows at twice and three times its length: it is taken out first."""
    best = None
    for _ in range(4):
        var = [sum(x * x for x in j) / len(j) if j else 0.0 for j in runs]
        z = {n: x for n in range(SHORTEST, high + 1) if (x := _score(runs, var, n)) is not None}
        if not z:
            return best
        n = max(z, key=lambda k: z[k])
        best = (n, z[n])
        if z[n] < SURE:
            return best if n >= shortest else None
        first = min((d for d in z if n % d == 0 and z[d] >= PART * z[n]), default=n)
        if first >= shortest:
            return best
        runs = [_without(j, first) for j in runs]
    return None


def _chance(n: int) -> float:
    """the largest of n scores when there is nothing"""
    s = math.sqrt(2 * math.log(n))
    return s - (math.log(math.log(n)) + math.log(4 * math.pi)) / (2 * s) + 0.5772 / s


def where(j, n: int) -> tuple[list[tuple[int, int, bool]], float]:
    """[(first message, last message, is the beat there)] for one recording, and how clearly the two differ"""
    size = n * max(4, -(-60 // n))
    step = max(1, size // 2)
    z = []
    for a in range(0, len(j) - size + 1, step):
        r = _ranks(j[a : a + size])
        k = size // n
        sd = math.sqrt(k * (size - k) * (size + 1) / 12)
        z.append((a, (max(sum(r[p::n]) for p in range(n)) - k * (size - 1) / 2) / sd))
    if len(z) < 3:
        return [], 0.0
    none = _chance(n)
    there = median(sorted((x for _, x in z), reverse=True)[: max(1, len(z) // 2)])
    line = (none + there) / 2
    out: list[list] = []
    for i, (a, _) in enumerate(z):
        near = [x for _, x in z[max(0, i - 1) : i + 2]]
        yes = median(near) > line
        lo, hi = a + (size - step) // 2 if i else 0, a + (size + step) // 2 if i + 1 < len(z) else len(j) + 1
        if out and out[-1][2] == yes:
            out[-1][1] = hi
        else:
            out.append([lo, hi, yes])
    return [tuple(x) for x in out], (there - none) / (math.sqrt(3 * size / n) - none)  # the most it could be


def distinct(rows) -> list[tuple[int, tuple]]:
    """without the messages that only repeat the one before: they were sent again, not planned again"""
    out = []
    for t, v in rows:
        if not out or v != out[-1][1]:
            out.append((t, v))
    return out


def runs_of(rows, hole: int = 1_000_000_000) -> list[list[tuple[int, tuple]]]:
    out: list[list] = []
    for r in rows:
        if out and r[0] - out[-1][-1][0] <= hole and len(r[1]) == len(out[-1][-1][1]):
            out[-1].append(r)
        else:
            out.append([r])
    return [x for x in out if len(x) >= FEWEST]


def planned(rows) -> dict | None:
    """rows: [(time in ns, joint positions)] of one topic. {"steps", "seconds", "sure", "with": [(from, to)], "without": [...]} or None"""
    runs = runs_of(distinct(rows))
    if sum(map(len, runs)) > MOST:
        keep, n = [], 0
        for r in runs:
            keep.append(r[: MOST - n])
            n += len(keep[-1])
            if n >= MOST:
                break
        runs = [r for r in keep if len(r) >= FEWEST]
    if not runs:
        return None
    gap = sum(r[-1][0] - r[0][0] for r in runs) / sum(len(r) - 1 for r in runs) / 1e9
    if gap <= 0:
        return None
    low, high = max(LOW, math.ceil(MIN_S / gap)), min(HIGH, int(MAX_S / gap))
    js = [jolts([v for _, v in r]) for r in runs]
    b = beat(js, low, high) if low <= high else None
    if not b or b[1] < SURE:
        return None
    part, times = leaves_path([[v for _, v in r] for r in runs], js, b[0])
    if part < OFF_PATH and (part < OR_SOME or times < TIMES):
        return None
    on, off, clear = [], [], []
    for r, j in zip(runs, js):
        cuts, c = where(j, b[0])
        clear.append(c)
        for lo, hi, yes in cuts:
            (on if yes else off).append((r[lo][0], r[min(hi, len(r) - 1)][0]))
    return {"steps": b[0], "seconds": b[0] * gap, "sure": b[1], "with": on, "without": off if clear and max(clear) > CLEAR else []}
