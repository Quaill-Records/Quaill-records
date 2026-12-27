"""A phone on the robot as an outside witness: its turning rate against the one in the robot's log.

The phone's file never passes through the robot, so somebody who edits the log would have to edit both, alike. Every edit that the
file's own bookkeeping cannot show (numbers changed in place, a stretch replaced) changes how the robot turned, and the phone knows
how it turned. How the phone was mounted and how its clock was set doesn't matter: both are worked out from the movement itself.

It sees turning only. A robot that drives straight or stands still gives nothing to compare, and the text says how much that was.
"""
from __future__ import annotations

import csv
import io
import math
import zipfile
from bisect import bisect_left
from collections import Counter
from operator import mul
from pathlib import Path
from statistics import median, median_low

from .findings import NS, clean, fmt_dur

HZ = 10
SPAN = 8 * HZ  # samples in one comparison
TURNING = 0.06  # rad/s, about 3 degrees a second: less is standing still
FITS = 0.8  # likeness of a stretch that agrees; 1 is the same
CLOSE = 0.993  # below this the phone could also have ridden along on another drive of the same route


def _number(x: str) -> float:
    v = float(x.strip().replace(",", "."))
    if not math.isfinite(v):
        raise ValueError(x)
    return v


def read_phone(path: str) -> list[tuple[float, float, float, float]]:
    """[(seconds, x, y, z in rad/s)] from a phone app's table, or from the .zip it was exported in"""
    p, text = Path(path), None
    if zipfile.is_zipfile(p):
        with zipfile.ZipFile(p) as z:
            names = sorted((n for n in z.namelist() if n.lower().endswith((".csv", ".txt")) and "meta" not in n.lower()), key=lambda n: "gyr" not in n.lower())
            for n in names:
                if z.getinfo(n).file_size < 500_000_000:
                    t = z.read(n).decode("utf-8", "replace")
                    if "gyr" in (t[:400] + n).lower():
                        text = t
                        break
    else:
        text = p.read_text("utf-8", "replace")
    if not text:
        raise ValueError("no table with a gyroscope in it")
    head = text.split("\n", 1)[0]
    sep = max("\t;,", key=head.count)
    rows = csv.reader(io.StringIO(text), delimiter=sep)
    names = [h.strip().lower() for h in next(rows, [])]
    turn = [i for i, h in enumerate(names) if "gyr" in h or "rad/s" in h or "°/s" in h or "deg/s" in h]
    if len(turn) < 3 or not names or "time" not in names[0]:
        raise ValueError("expected a time column and three gyroscope columns (rad/s or °/s)")
    unit = 0.017453292519943295 if any(u in names[turn[0]] for u in ("°/s", "deg/s")) else 1.0
    tick = next((s for u, s in (("ns", 1e-9), ("us", 1e-6), ("µs", 1e-6), ("ms", 1e-3)) if f"({u})" in names[0].replace("[", "(").replace("]", ")")), 1.0)
    out = []
    for r in rows:
        try:
            out.append((_number(r[0]) * tick, *(_number(r[i]) * unit for i in turn[:3])))
        except (ValueError, IndexError):
            continue
    out.sort()
    if len(out) < 2 * SPAN:
        raise ValueError("too short to compare")
    return out


def grid(rows: list[tuple], start: float, n: int) -> list[list[float]]:
    """each column as its average over every step of 1/HZ s from `start`: how far it turned in that step, not the mean of the readings that
    happen to be there. Sensors skip readings, and in a fast shake the mean of the rest is wrong. 0 where nothing was recorded"""
    cols = [[0.0] * n for _ in rows[0][1:]]
    for a, b in zip(rows, rows[1:]):
        t, end = a[0] - start, b[0] - start
        if end <= t or end - t > 1:
            continue
        slope = [(y - x) / (end - t) for x, y in zip(a[1:], b[1:])]
        i = max(0, int(t * HZ))
        while i < n and i / HZ < end:
            x, y = max(t, i / HZ), min(end, (i + 1) / HZ)
            if y > x:
                for c, (v, m) in enumerate(zip(a[1:], slope)):
                    cols[c][i] += (v + m * ((x + y) / 2 - t)) * (y - x) * HZ
            i += 1
    return cols


def silences(rows: list[tuple], start: float, n: int) -> list[bool]:
    """which steps of the grid nothing was recorded in: longer than one step and a half, and far longer than this sensor usually takes"""
    t = [r[0] for r in rows]
    apart = [b - a for a, b in zip(t, t[1:])]
    long = max(0.15, 4 * median(apart))
    out = [False] * n
    for a, d in zip(t, apart):
        if d > long:
            for k in range(max(0, int((a - start) * HZ)), min(n, int((a + d - start) * HZ) + 1)):
                out[k] = True
    return out


def direction(phone: list[list[float]], want: list[float]) -> list[float] | None:
    """the three weights that turn the phone's axes into the robot's one, by least squares"""
    a = [[sum(map(mul, p, q)) + (1e-6 if p is q else 0) for q in phone] + [sum(map(mul, p, want))] for p in phone]
    for i in range(3):
        k = max(range(i, 3), key=lambda r: abs(a[r][i]))
        a[i], a[k] = a[k], a[i]
        if abs(a[i][i]) < 1e-12:
            return None
        for r in range(3):
            if r != i:
                f = a[r][i] / a[i][i]
                a[r] = [x - f * y for x, y in zip(a[r], a[i])]
    return [a[i][3] / a[i][i] for i in range(3)]


def rotation(phone: list[list[float]], want: list[list[float]]) -> list[list[float]]:
    """the one rotation that turns the phone's three axes into the robot's best (Horn 1987)"""
    (a, b, c), (d, e, f), (g, h, i) = [[sum(map(mul, p, w)) for w in want] for p in phone]
    N = [[a + e + i, f - h, g - c, b - d], [f - h, a - e - i, b + d, c + g], [g - c, b + d, e - a - i, f + h], [b - d, c + g, f + h, i - a - e]]
    most = max(sum(map(abs, r)) for r in N) or 1.0
    N = [[x / most + (j == k) for k, x in enumerate(r)] for j, r in enumerate(N)]
    for _ in range(14):  # the matrix times itself again and again leaves its largest eigenvector
        N = [[sum(map(mul, r, c)) for c in zip(*N)] for r in N]
        most = max(abs(x) for r in N for x in r)
        N = [[x / most for x in r] for r in N]
    q = max(N, key=lambda r: sum(map(mul, r, r)))
    size = sum(map(mul, q, q)) ** 0.5
    w, x, y, z = (v / size for v in q)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def alike(a: list[list[float]], b: list[list[float]]) -> float:
    """1 when both turn the same way at the same rate, 0 when they have nothing to do with each other"""
    size = sum(sum(map(mul, x, x)) for x in (*a, *b))
    return 2 * sum(sum(map(mul, x, y)) for x, y in zip(a, b)) / size if size else 0.0


def _turned(P: list[list[float]], u: list[list[float]]) -> list[list[float]]:
    """the phone's rates along the robot's axes"""
    return [[r[0] * x + r[1] * y + r[2] * z for x, y, z in zip(*P)] for r in u]


def _sizes(u: list[list[float]]) -> list[float]:
    return [sum(x * x for x in r) ** 0.5 for r in u]


def _piece(M: list[list[float]], a: int, b: int) -> list[list[float]]:
    return [x[a:b] for x in M]


def _rough(M: list[list[float]], step: int) -> list[float]:
    """how fast it turns, whatever the axis, in coarse steps"""
    v = [sum(x * x for x in c) ** 0.5 for c in zip(*M)]
    return [sum(v[i : i + step]) for i in range(0, len(v), step)]


def _mount(W, P, lag: int, a: int, b: int) -> list[list[float]] | None:
    """the mounting if the log's samples a..b are the phone's a+lag..b+lag, or None when that cannot be: the same turn is the same number of degrees on both"""
    a, b = max(a, -lag), min(b, len(P[0]) - lag)
    if b - a < SPAN:
        return None
    here = _piece(P, a + lag, b + lag)
    there = _piece(W, a, b)
    if len(W) == 3:
        # as a rigid box, not axis by axis: a drone often tilts around one axis only, and then the others alone give no direction
        u = rotation(here, there)
        size = [sum(sum(map(mul, x, x)) for x in M) for M in (there, here)]
        if not size[1] or not 0.5 < size[0] / size[1] < 2:
            return None
    else:
        u = [direction(here, w) for w in there]
        if None in u or not all(0.7 < x < 1.4 for x in _sizes(u)):
            return None
    return u if alike(there, _turned(here, u)) > FITS else None


def _line_up(W, P) -> tuple[int, list[list[float]], int] | None:
    """(lag, mounting, how many stretches agree) that make the most of the log agree with the phone"""
    n, m, step = len(W[0]), len(P[0]), HZ // 2
    cw, cp = _rough(W, step), _rough(P, step)
    # the liveliest parts of the log, each placed alone, so that a cut elsewhere doesn't spoil it
    long = 3 * SPAN
    parts = sorted(range(0, max(1, n - long + 1), long // 2), key=lambda a: -sum(cw[a // step : (a + long) // step]))[:8]
    found = set()
    for a in [None, *parts]:
        v, at = (cw, 0) if a is None else (cw[a // step : (a + long) // step], a // step)
        scores = []
        for k in range(-len(v) // 2, len(cp) - len(v) // 2):
            lo = max(0, -k)
            q = cp[k + lo : k + len(v)]
            size = sum(map(mul, q, q))
            if size:
                scores.append((sum(map(mul, v[lo:], q)) / size**0.5, k - at))
        for _, k in sorted(scores, reverse=True)[:4]:
            found.add((a, k * step))
    best = None
    tried: set[int] = set()
    for a, lag in sorted(found, key=str):
        for lag in range(lag - step, lag + step + 1):
            if (a, lag) in tried:
                continue
            tried.add((a, lag))
            u = _mount(W, P, lag, a or 0, n if a is None else a + long)
            if not u:
                continue
            said = _turned(P, u)
            agree = 0.0
            for b in range(max(0, -lag), min(n, m - lag) - SPAN + 1, SPAN // 2):
                x, y = _piece(W, b, b + SPAN), _piece(said, b + lag, b + lag + SPAN)
                if sum(any(abs(z) > TURNING for z in c) for c in zip(*x)) >= HZ and (f := alike(x, y)) > FITS:
                    agree += f
            if not best or agree > best[2]:
                best = (lag, u, agree)
    return best


def _apart(F: list, G: list) -> list[float]:
    """how far the two are from each other at each step. The steps of the two seldom begin at the same instant: in a fast shake half a step
    alone looks like a difference, so the best of three shifts counts, the same one for a whole second"""
    n, tries = len(G), []
    for shift in (0, -0.5, 0.5):
        lo, hi = math.floor(shift), math.ceil(shift)
        e = []
        for i in range(n):
            f, g = (F[i + lo] if 0 <= i + lo < n else None), (F[i + hi] if 0 <= i + hi < n else None)
            if not F[i]:
                e.append(0.0)
            else:
                f, g = f or F[i], g or F[i]
                e.append(sum(((x + y) / 2 - z) ** 2 for x, y, z in zip(f, g, G[i])) ** 0.5)
        total = [0.0]
        for x in e:
            total.append(total[-1] + x)
        tries.append((e, [total[min(n, i + 6)] - total[max(0, i - 5)] for i in range(n)]))
    return [min(tries, key=lambda t: t[1][i])[0][i] for i in range(n)]


def _gains(F: list, G: list) -> list[float | None]:
    """the log's turning as a share of the phone's, over two seconds around each step; None where they turn too little or not alike"""
    n = len(G)
    sums = [(0.0, 0.0, 0.0)]
    for f, g in zip(F, G):
        x, y, z = sums[-1]
        sums.append((x + sum(map(mul, f, g)), y + sum(map(mul, f, f)), z + sum(map(mul, g, g))) if f else (x, y, z))
    out: list[float | None] = []
    for i in range(n):
        a, b = max(0, i - HZ), min(n, i + HZ + 1)
        fg, ff, gg = (p - q for p, q in zip(sums[b], sums[a]))
        out.append(fg / ff if F[i] and ff > (b - a) * 4 * TURNING**2 and gg > 0 and fg > 0.985 * (ff * gg) ** 0.5 else None)
    return out


def compare(turns: list[tuple], phone: list[tuple]) -> dict:
    """turns: [(seconds, rad/s around one axis or around x, y, z)] from the log. Where the two agree, where they don't, and where time is
    missing in one of them: {"same", "offset", "checked", "moving", "steps", "stretches", "log_rates", "phone_rates"}; seconds count from the log's start."""
    t0, p0 = turns[0][0], phone[0][0]
    n, m = int((turns[-1][0] - t0) * HZ) + 1, int((phone[-1][0] - p0) * HZ) + 1
    W, P = grid(turns, t0, n), grid(phone, p0, m)
    quiet, dumb = silences(turns, t0, n), silences(phone, p0, m)
    # a phone's sensor has a small constant error. To begin with: what it says most of the time is "still"; below, once the two are lined up, better
    P = [[x - c for x in p] for p, c in ((p, median(p)) for p in P)]
    out: dict = {"same": False, "seconds": n / HZ, "steps": [], "stretches": [], "silent": [], "checked": 0.0, "moving": 0.0}
    best = _line_up(W, P)
    if not best or best[2] < 1.5:
        return out
    lag, u, _ = best
    u = [[x / k for x in r] for r, k in zip(u, _sizes(u))]
    full = _turned(P, u)
    rows, last, looked = [], 0, 0
    for a in range(0, max(1, n - SPAN + 1), SPAN // 8):
        x = _piece(W, a, a + SPAN)

        def fit(k: int) -> float:
            b = a + lag + k
            return alike(x, _piece(full, b, b + SPAN)) if 0 <= b and b + SPAN <= m else -1.0

        busy = sum(any(abs(z) > TURNING for z in c) for c in zip(*x)) >= HZ
        if not busy:
            continue
        near = max(range(-3, 4), key=lambda k: fit(last + k))
        if fit(last + near) > FITS:
            last += near
            rows.append((a, last))
            continue
        b = max(0, a + lag + last)
        if any(quiet[a : a + SPAN]) or any(dumb[b : b + SPAN]):
            continue  # one of them recorded nothing for a moment here: that it doesn't fit says nothing, and what fits elsewhere is chance
        k = last
        if looked < 4_000_000:  # looking everywhere takes a while, so not without end
            looked += n + m
            k = max(range(-n, m), key=fit)
        rows.append((a, k if fit(k) > 0.9 else None))
        if len(rows) > 2 and all(r[1] is not None and abs(r[1] - k) < 4 for r in rows[-3:]):
            last = k
    # a step: from one lag to another, both held for a while. A stretch that matches somewhere else only once is no step.
    held: list[list[int]] = []
    for a, k in rows:
        if k is None:
            continue
        if held and abs(held[-1][2] - k) < 4:
            held[-1][1:] = [a, k, held[-1][3] + 1]
        else:
            held.append([a, a, k, 1])
    held = [h for h in held if h[3] >= 3]
    # the phone recorded once, in order: the longest run of stretches that lie in the phone's recording in the log's order
    chain: list[tuple[int, int]] = []
    for i, h in enumerate(held):
        size, before = max(((chain[j][0], j) for j in range(i) if held[j][1] + held[j][2] <= h[0] + h[2]), default=(0, -1))
        chain.append((size + h[3], before))
    joined: list[list[int]] = []
    for h in held:
        if joined and abs(joined[-1][2] - h[2]) < 4:
            joined[-1][1:3] = h[1:3]
            joined[-1][3] += h[3]
        elif len(joined) > 1 and abs(joined[-2][2] - h[2]) < 4 and joined[-1][3] < min(joined[-2][3], 12):
            joined.pop()  # there and back again: one moment that looked like another, not time that is missing and then too much
            joined[-1][1:3] = h[1:3]
            joined[-1][3] += h[3]
        else:
            joined.append(list(h))
    if chain and max(c[0] for c in chain) < 0.6 * len(rows):
        return out  # turns that look alike, picked from all over: another drive
    for x, y in zip(joined, joined[1:]):
        out["steps"].append({"from": x[1] / HZ, "to": (y[0] + SPAN) / HZ, "size": (y[2] - x[2]) / HZ})
    if not joined:
        return out
    # step by step, each with the lag that holds there, and both smoothed over half a second: the log's times wobble a little
    # the lag that the stretches around it agree on: a phone's clock drifts a little, and one stretch alone can be a few steps off
    near_by = [[(a + SPAN // 2, k) for a, k in rows if k is not None and h[0] <= a <= h[1] and abs(k - h[2]) < 4] for h in joined]
    follow, at = [], [0] * len(joined)
    for i in range(n):
        x = next((x for x, h in enumerate(joined) if i < h[1] + SPAN), len(joined) - 1)
        here = near_by[x]
        while at[x] + 1 < len(here) and here[at[x] + 1][0] <= i:
            at[x] += 1
        j = i + lag + int(median_low(k for _, k in here[max(0, at[x] - 4) : at[x] + 5]))
        follow.append([f[j] for f in full] if 0 <= j < m and not dumb[j] else None)

    # what is left between the two most of the time is the sensors' constant error; more than that many rad/s it never is
    for c in range(len(W)):
        rest = [f[c] - W[c][i] for i, f in enumerate(follow) if f and not quiet[i]]
        error = max(-0.1, min(0.1, median(rest))) if rest else 0.0
        follow = [f and [x - error * (k == c) for k, x in enumerate(f)] for f in follow]

    def smooth(M):
        return [None if any(x is None for x in M[max(0, i - 2) : i + 3]) else [sum(c) / len(c) for c in zip(*M[max(0, i - 2) : i + 3])] for i in range(len(M))]

    F, G = smooth(follow), smooth([None if q else list(c) for q, c in zip(quiet, zip(*W))])
    F = [f if g else None for f, g in zip(F, G)]  # only where both were recording
    off = _apart(F, G)
    good = {i for a, k in rows if k is not None and any(h[0] <= a <= h[1] and abs(h[2] - k) < 4 for h in joined) for i in range(a, a + SPAN)}
    usual = sorted(off[i] for i in good if i < n and F[i] and max(map(abs, (*F[i], *G[i]))) > TURNING) or [0.0]
    much = max(TURNING, 4 * usual[len(usual) // 2])  # by how much this phone and this log usually differ while turning
    apart = [0] * n
    for i in range(n):
        if F[i]:
            a, b = sum(x * x for x in G[i]) ** 0.5, sum(x * x for x in F[i]) ** 0.5
            apart[i] = 0 if off[i] < max(much, 0.35 * max(a, b)) else 1 if b > 3 * a else 2 if a > 3 * b else 3
    # two sensors on one robot turn alike to within a percent; the same route driven a second time doesn't come that close
    kept = [alike(_piece(W, a, a + SPAN), _piece(full, a + lag + k, a + lag + k + SPAN)) for a, k in rows if k is not None and any(h[0] <= a <= h[1] and abs(h[2] - k) < 4 for h in joined)]
    out["close"] = round(median(kept), 3) if kept else 0.0
    # a turn made smaller or larger by a fixed share still has the same shape, so its size is looked at by itself,
    # by a phone that otherwise fits closely
    gain = _gains(F, G) if out["close"] >= CLOSE else []
    known = [g for g in gain if g]
    if known:
        mid = median(known)
        slack = max(0.12, 8 * median(abs(g - mid) for g in known))
        for i, g in enumerate(gain):
            if g and abs(g / mid - 1) > slack and not apart[i]:
                apart[i] = 3
    i = 0
    while i < n:
        if not apart[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and any(apart[j + 1 : j + 6]):
            j += 1
        kinds = [k for k in apart[i : j + 1] if k]
        if len(kinds) >= HZ and not any(s["from"] * HZ - HZ <= j and i <= s["to"] * HZ + HZ for s in out["steps"]):
            x, y = (sum(sum(z * z for z in M[t]) ** 0.5 for t in range(i, j + 1) if F[t]) for M in (G, F))
            out["stretches"].append({"from": i / HZ, "to": (j + 1) / HZ, "who": {1: "phone", 2: "log", 3: "both"}[max(set(kinds), key=kinds.count)], "share": round(x / y, 2) if y else None})
        i = j + 1
    i = 0
    while i < n:  # the log has nothing here, and says so by its times; the phone went on
        j = i
        while j < n and quiet[j]:
            j += 1
        if j > i and sum(any(abs(x) > TURNING for x in f) for f in follow[i:j] if f) >= HZ // 2:
            out["silent"].append({"from": i / HZ, "to": j / HZ})
        i = max(j, i + 1)
    out["same"] = True
    out["offset"] = lag / HZ
    out["checked"] = sum(f is not None for f in follow) / HZ
    out["moving"] = sum(f is not None and any(abs(z) > TURNING for z in (*f, *c)) for f, c in zip(follow, zip(*W))) / HZ
    out["log_rates"], out["phone_rates"] = [[round(x, 3) for x in w] for w in W], [None if f is None else [round(x, 3) for x in f] for f in follow]
    return out


def turns_of(path: str) -> tuple[list[tuple], str]:
    """([(seconds, rad/s ...)], where they come from) of a robot's or drone's log"""
    from .ardupilot import read_bin
    from .flight import is_flight_log, read_ulog

    if is_flight_log(path):
        data = Path(path).read_bytes()
        if data[:4] == b"ULog":
            u = read_ulog(data, {"vehicle_angular_velocity": ("xyz",)})
            return [(r[0] / 1e6, *r[1]) for r in u["rows"].get("vehicle_angular_velocity", []) if r[1] and all(map(math.isfinite, r[1]))], "the drone's own turning rates"
        rows = [r for r in read_bin(data, {"IMU": {"GyrX", "GyrY", "GyrZ"}})["rows"].get("IMU", []) if not r.get("I")]
        return [(r["TimeUS"] / 1e6, r["GyrX"], r["GyrY"], r["GyrZ"]) for r in rows if all(math.isfinite(r[k]) for k in ("GyrX", "GyrY", "GyrZ"))], "the drone's own turning rates"
    from .inputs import open_log

    by: dict[str, list] = {}
    felt: dict[str, list] = {}
    for m in open_log(path).messages:
        if m.motion:
            by.setdefault(m.topic, []).append((m.log_time / NS, m.motion[3]))
        elif m.felt and all(map(math.isfinite, m.felt[:3])):
            felt.setdefault(m.topic, []).append((m.log_time / NS, *m.felt[:3]))
    if not by:  # no wheels: then the robot's own inertial sensor, the one that was read most often
        topic = max(felt, key=lambda k: len(felt[k]), default="")
        return felt.get(topic, []), topic
    topic = max(by, key=lambda k: (sum(abs(x[1]) > TURNING for x in by[k]), len(by[k])))
    return [r for r in by[topic] if math.isfinite(r[1])], topic


def held_against(log: str, phone: str) -> dict:
    turns, source = turns_of(log)
    out = {"log": log, "phone_file": phone, "source": source}
    if len(turns) < 2 * SPAN:
        return out | {"answer": "can't tell", "why": "the log doesn't say how fast the robot turned (it needs wheel odometry, an inertial sensor, or a PX4 or ArduPilot flight log), or it is too short"}
    r = compare(turns, read_phone(phone))
    if not r["same"]:
        return out | r | {"answer": "can't tell", "why": "nothing in the log could be matched with the phone's recording. Either the robot hardly turned, or the two aren't from the same drive"}
    return out | r | {"answer": "they disagree" if r["steps"] or r["stretches"] else "they agree"}


def render_phone(d: dict) -> str:
    clock = lambda s: f"{int(s // 60):02d}:{s % 60:04.1f}"  # noqa: E731
    L = [d["log"], f"held against {d['phone_file']}", ""]
    if d["answer"] == "can't tell":
        return "\n".join(map(clean, [*L, "CAN'T TELL. " + d["why"][0].upper() + d["why"][1:] + "."]))
    turned = f"The robot turned for {fmt_dur(int(d['moving'] * NS))} of the {fmt_dur(int(d['checked'] * NS))} that both recorded. Only turning can be compared."
    if d["answer"] == "they agree":
        L += ["THE PHONE AND THE LOG AGREE.", turned, "So no change to how the robot turned shows, and no piece missing next to a turn. A small change can still go unseen, and so can one by somebody who changed the phone's file alike."]
    else:
        L += ["THE PHONE AND THE LOG DISAGREE.", turned, ""]
        for s in d["steps"]:
            L.append(f"  {clock(s['from'])} to {clock(s['to'])}  " + (f"about {s['size']:.1f} s are missing from the log somewhere in here: the phone went on recording" if s["size"] > 0 else f"the log has about {-s['size']:.1f} s more than the phone somewhere in here"))
        say = {"phone": "the robot turned and the log doesn't show it", "log": "the log shows a turn that the phone didn't feel", "both": "both turned, but not alike"}
        much = lambda s: f", the log shows {s['share']:.0%} of the turning that the phone felt" if s["who"] == "both" and s["share"] and abs(s["share"] - 1) > 0.1 else ""  # noqa: E731
        L += [f"  {clock(s['from'])} to {clock(s['to'])}  {say[s['who']]}{much(s)}" for s in d["stretches"][:20]]
        if len(d["stretches"]) > 20:
            L.append(f"  and {len(d['stretches']) - 20} more")
        kinds = Counter(s["who"] for s in d["stretches"])
        if kinds["log"] or kinds["phone"] or kinds["both"]:
            L += ["", "Wheels that slip turn the log and not the phone; a robot that is pushed, or a phone that came loose, turns the phone and not the log. Look at those moments before you say that somebody changed something."]
        if d["steps"]:
            L += ["", "Missing time can also be a recorder that was stopped and started, if the log says so elsewhere."]
    if d.get("silent"):
        L += ["", "The log recorded nothing about turning while the phone felt turns: " + ", ".join(f"{clock(s['from'])} to {clock(s['to'])}" for s in d["silent"][:8]) + ("" if len(d["silent"]) <= 8 else f" and {len(d['silent']) - 8} more") + ". That is a gap in the log, not a contradiction."]
    if d["close"] < CLOSE:
        L += ["", "Check that the two are from the same drive. They turn alike, but the same route driven a second time could look like this too."]
    return "\n".join(map(clean, [*L, "", "Not compared: driving straight ahead, standing still, and who gave the commands."]))
