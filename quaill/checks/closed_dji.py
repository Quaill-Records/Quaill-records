"""Rounds of data missing from a DJI flight record, although the app's clock runs on.

The drone counts the seconds that it has flown (0.1 s steps) and sends the count with every round. Where the count jumps against the app's clock for good, and the
position or the height jumps at the same moment, rounds are missing there. A poor radio link does that as well as somebody who cuts a piece out, so it accuses nobody.
"""
from __future__ import annotations

import math
import struct
from collections import deque

from .closed import _stands_out

STEP, PLACE, HEIGHT = 0.35, 0.5, 0.5  # s, m, m: smaller jumps say nothing here


def _steps(rows):
    """[(from, to, s)]: how much further the drone's count went than the app's clock, for good. A poor radio link delays the rounds and lets them
    arrive in a bunch, so the earliest arrivals of 15 seconds count, on each side"""
    d = [f - t / 1e6 for t, f, *_ in rows]
    w = 150
    before, after = [], [0.0] * len(d)
    q = deque()
    for i, x in enumerate(d):  # the largest of the last w, without this one
        before.append(d[q[0]] if q else x)
        while q and d[q[-1]] <= x:
            q.pop()
        q.append(i)
        if q[0] <= i - w:
            q.popleft()
    q.clear()
    for i in range(len(d) - 1, -1, -1):
        while q and d[q[-1]] <= d[i]:
            q.pop()
        q.append(i)
        if q[0] >= i + w:
            q.popleft()
        after[i] = d[q[0]]
    return [(rows[i - 1][0], rows[i][0], max(0.0, after[i] - before[i])) for i in range(30, len(d) - 30)]


def _jumps(rows):
    """rows: [(us of the app, s flown, lon, lat in rad, m high, m/s east, north)]"""
    rows = [b for a, b in zip([None, *rows], rows) if a is None or b[1:] != a[1:]]
    if len(rows) < 60:
        return {}
    k = math.cos(rows[len(rows) // 2][3]) * 6_371_000
    move, rise = [], []
    for p, q in zip(rows, rows[1:]):
        s = max(0.0, q[1] - p[1])  # the drone's own time: the app's clock jitters
        if (q[0] - p[0]) / 1e6 > s + 1 or not (p[2] and q[2]):
            continue
        s = min(s, 0.3 + (q[0] - p[0]) / 1e6)
        move.append((p[0], q[0], max(0.0, math.hypot((q[2] - p[2]) * k - (p[5] + q[5]) * s / 2, (q[3] - p[3]) * 6_371_000 - (p[6] + q[6]) * s / 2))))
        rise.append((p[0], q[0], abs(q[4] - p[4] - (p[7] + q[7]) * s / 2)))
    found = {"count": [], "place": [], "height": []}
    st = _steps(rows)
    for i, (a, b, x) in enumerate(st):
        if x >= STEP and i + 1 < len(st) and st[i + 1][2] < x / 2:  # the last moment before the earlier side has seen the jump, too
            found["count"].append((a - 500_000, b + 200_000, x / 0.05, x))
    found["place"] = [r for r in _stands_out(move, "place") if r[3] > PLACE]
    found["height"] = [r for r in _stands_out(rise, "height") if r[3] > HEIGHT]
    return found


def _judged(found):
    """the count must jump, and the position or the height at the same moment; a count that also jumps elsewhere without them must do so by twice as much"""
    out, alone = [], []
    for a, b, r, x in (found or {}).get("count", []):
        who = {"count": (r, x)}
        for n in ("place", "height"):
            for c, d, s, y in found[n]:
                if a <= c and d <= b and len(found[n]) <= 4:
                    who[n] = (s, y)
        if len(who) > 1:
            out.append({"from": a, "to": b, "who": who, "seconds": x})
        else:
            alone.append(x)
    return [c for c in out if c["seconds"] > 2 * max(alone, default=0)]


def rounds_missing(rounds) -> list[dict]:
    """rounds: [(us of the app, 44 or more bytes of the drone's report)]. [{"from", "to", "seconds"}]"""
    rows = []
    for t, b in rounds:
        lon, lat, high, north, east, up = struct.unpack_from("<2d4h", b)
        if abs(lon) <= 3.2 and abs(lat) <= 1.6:  # else a damaged round
            rows.append((t, struct.unpack_from("<H", b, 42)[0] / 10, lon, lat, high / 10, east / 10, north / 10, -up / 10))
    count = [x[1] for x in rows]
    usual = [sorted(count[max(0, i - 2) : i + 3])[len(count[max(0, i - 2) : i + 3]) // 2] for i in range(len(count))]
    rows = [x for x, u in zip(rows, usual) if abs(x[1] - u) < 0.5]  # a count that only climbs is its own middle; a lone damaged one isn't
    return [{k: c[k] for k in ("from", "to", "seconds")} for c in _judged(_jumps(rows))]
