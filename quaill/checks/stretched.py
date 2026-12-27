"""Recordings filled up to a higher rate. Between two true readings a program puts one or more made-up ones, on a line or a curve. Nothing repeats, so it isn't
seen as an arm read too seldom. But a made-up reading lies much closer to the middle of its neighbours than a true one, and that comes back every 2nd, 3rd, 4th or 5th frame."""
import math

PIECE, LEAST = 120, 8  # frames in a piece; pieces needed for an answer
RHYTHM = 0.35          # share of the ups and downs explained by the rhythm

CURVE = {2: (-1 / 16, 9 / 16, 9 / 16, -1 / 16), 3: (-2 / 27, 7 / 9, 1 / 3, -1 / 27)}  # Catmull-Rom, the first made-up reading after a true one


def stretched(states, episodes) -> dict | None:
    """{every, share, pieces}: one reading in `every` is true. None when too little moves to tell."""
    runs, start = [], 0
    for i in range(1, len(states) + 1):
        if i == len(states) or episodes[i] != episodes[start]:
            runs.append((start, i)); start = i
    total, curve, n = [0.0] * 6, [0.0] * 4, 0
    pieces = [s for a, b in runs for s in range(a, b - PIECE - 1, PIECE)]
    for s in pieces[:: max(1, len(pieces) // 150)]:
        for j in range(min(map(len, states[s : s + PIECE + 2]))):
            x = [r[j] for r in states[s : s + PIECE + 2]]
            step = [abs(c - a) / 2 for a, c in zip(x, x[2:])]
            if sum(v > 0 for v in step) < 0.9 * PIECE or sum(a == b for a, b in zip(x, x[1:])) > 0.05 * PIECE:
                continue  # it stands still, or was read too seldom: gaps.stuck_readings
            tiny = 1e-3 * sorted(step)[PIECE // 2] or 1e-12
            off = [math.log(abs(b - (a + c) / 2) + tiny) for a, b, c in zip(x, x[1:], x[2:])]
            if not all(map(math.isfinite, off)):
                continue
            mean = sum(off) / PIECE
            spread = sum((v - mean) ** 2 for v in off)
            if spread < 1e-9:
                continue
            for p in (2, 3, 4, 5):
                total[p] += sum(len(g) * (sum(g) / len(g) - mean) ** 2 for g in (off[k::p] for k in range(p))) / spread
            for p, (far, near, near2, far2) in CURVE.items():  # the same on a smooth curve through the four true readings around it
                m = [math.log(abs(x[i] - (far * x[i - p - 1] + near * x[i - 1] + near2 * x[i + p - 1] + far2 * x[i + 2 * p - 1])) + tiny) for i in range(p + 1, len(x) - 2 * p + 1)]
                mean = sum(m) / len(m)
                spread = sum((v - mean) ** 2 for v in m)
                curve[p] += sum(len(g) * (sum(g) / len(g) - mean) ** 2 for g in (m[k::p] for k in range(p))) / spread if spread > 1e-9 else 0
            n += 1
    if n < LEAST:
        return None
    share = {p: total[p] / n for p in (2, 3, 4, 5)}
    if max(curve) / n > max(share.values()):
        share = {p: curve[p] / n for p in CURVE}
    top = max(share.values())
    every = min(p for p in share if share[p] > 0.9 * top)  # a rhythm of 2 also shows at 4
    return {"every": every if top >= RHYTHM else 0, "best": every, "share": round(top, 3), "pieces": n}
