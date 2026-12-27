"""Which curve did somebody's joystick program use? Worked out from the speeds themselves, when it isn't one of the usual ones.

A stick has steps. A curve makes them wider and wider, but smoothly, so that each speed can be given the number of its step: neighbours first,
then outwards. Through these numbers goes either a power (x ** p) or a mix of straight and cubed (a x**3 + b x); no other kind is tried. What
comes out is only a proposal: the speeds, bent back by it, then have to pass the same test as those of a straight stick."""
from __future__ import annotations

import math
from collections.abc import Callable

FEWEST = 20  # different speeds
OFF = 0.2  # of a step that a speed may miss its number by, while they are being numbered
LEFT_OUT = 0.1  # of the speeds, at most


def _least(rows: list[list[float]], y: list[float]) -> list[float] | None:
    """least squares, by elimination"""
    n = len(rows[0])
    M = [[sum(r[i] * r[j] for r in rows) for j in range(n)] + [sum(r[i] * v for r, v in zip(rows, y))] for i in range(n)]
    for i in range(n):
        p = max(range(i, n), key=lambda r: abs(M[r][i]))
        if abs(M[p][i]) < 1e-14:
            return None
        M[i], M[p] = M[p], M[i]
        for r in range(n):
            if r != i:
                f = M[r][i] / M[i][i]
                M[r] = [a - f * b for a, b in zip(M[r], M[i])]
    return [M[i][n] / M[i][i] for i in range(n)]


def _onwards(K: list[int], U: list[float], rest: list[float], way: int) -> int:
    """numbers the speeds in `rest`, nearest first, going up (1) or down (-1); returns how many fit no number"""
    missed = 0
    for u in rest:
        a, b, c = (K[-1], U[-1]), (K[-4], U[-4]), (K[-7] if len(K) > 6 else K[0], U[-7] if len(U) > 6 else U[0])
        s1, s2 = (a[1] - b[1]) / (a[0] - b[0]), (b[1] - c[1]) / (b[0] - c[0]) if b[0] != c[0] else 0.0
        bend = (s1 - s2) / (a[0] - c[0]) if b[0] != c[0] else 0.0
        at = lambda k: a[1] + s1 * (k - a[0]) + bend * (k - a[0]) * (k - b[0])
        best = min(range(1, 13), key=lambda m: abs(at(a[0] + way * m) - u))
        k = a[0] + way * best
        if abs(at(k) - u) <= OFF * abs(at(k) - at(k - way)):
            K.append(k)
            U.append(u)
        else:
            missed += 1
    return missed


def numbered(vals: list[float]) -> tuple[list[int], list[float]] | None:
    """(number of the step, speed) for nearly all of these sorted speeds"""
    gaps = [b - a for a, b in zip(vals, vals[1:])]
    starts = sorted(range(len(gaps) - 5), key=lambda i: max(gaps[i : i + 6]) / min(gaps[i : i + 6]))[:8]
    best = None
    for i in starts:
        if max(gaps[i : i + 6]) > 1.4 * min(gaps[i : i + 6]):
            break
        up, down = (list(range(7)), vals[i : i + 7]), (list(range(6, -1, -1)), vals[i : i + 7][::-1])
        missed = _onwards(*up, vals[i + 7 :], 1) + _onwards(*down, vals[:i][::-1], -1)
        if missed <= LEFT_OUT * len(vals) and (best is None or missed < best[0]):
            best = (missed, down[0][:6:-1] + up[0], down[1][:6:-1] + up[1])
    return best and best[1:]


def _straightness(K: list[int], U: list[float], p: float) -> float:
    x = [u ** (1 / p) for u in U]
    n, mk, mx = len(K), sum(K) / len(K), sum(x) / len(x)
    s = sum((k - mk) * (v - mx) for k, v in zip(K, x)) / sum((k - mk) ** 2 for k in K)
    return math.sqrt(sum((v - mx - s * (k - mk)) ** 2 for k, v in zip(K, x)) / n) / (abs(s) or 1e-9)


def bends(speeds: list[float]) -> list[tuple[str, Callable[[float], float]]]:
    """speeds: different ones, from 0 to 1. [(name, what bends them back)]"""
    near, vals = 2e-6, []
    for v in sorted(v for v in speeds if 1e-4 < v < 0.995):
        if not vals or v - vals[-1] > near:
            vals.append(v)
    if len(vals) < FEWEST or not (found := numbered(vals)):
        return []
    K, U = found
    out = []
    whole, fast = (K, U), (K[len(K) // 3 :], U[len(U) // 3 :])  # near zero the steps change too quickly to be numbered safely
    K, U = fast
    lo, hi = 1.02, 5.0
    grid = [lo + (hi - lo) * i / 60 for i in range(61)]
    p = min(grid, key=lambda q: _straightness(K, U, q))
    a, b = max(lo, p - 0.07), p + 0.07
    for _ in range(45):
        c, d = a + 0.382 * (b - a), a + 0.618 * (b - a)
        a, b = (a, d) if _straightness(K, U, c) < _straightness(K, U, d) else (c, b)
    p = (a + b) / 2
    if _straightness(K, U, p) < 0.05:
        out.append((f"to the power of {p:.3g}", lambda y, p=p: y ** (1 / p)))
    K, U = whole
    # a x**3 + b x with x = k + o is a cubic in k; shifted so that it has no square part, it has to go through zero
    mid = (K[0] + K[-1]) / 2
    half = max(1.0, (K[-1] - K[0]) / 2)
    c = _least([[1.0, z, z * z, z**3] for z in ((k - mid) / half for k in K)], U)
    if c and c[3] > 1e-6:
        o = c[2] / (3 * c[3])
        b1 = c[1] - 3 * c[3] * o * o
        if b1 > 0:
            # refined with the zero built in: u = a x**3 + b x, x = z + o
            for _ in range(12):
                xs = [(k - mid) / half + o for k in K]
                g = _least([[x**3, x, 3 * c[3] * x * x + b1] for x in xs], U)
                if not g or g[0] <= 0 or g[1] <= 0:
                    return out
                c[3], b1, d = g[0], g[1], g[2]
                o += d
            xs = [(k - mid) / half + o for k in K]
            error = math.sqrt(sum((c[3] * x**3 + b1 * x - u) ** 2 for x, u in zip(xs, U)) / len(U))
            a3 = c[3]
            if xs[0] > 0 and error < 0.05 * b1 / half:

                def back(y: float) -> float:
                    x = y / (b1 + a3)
                    for _ in range(60):
                        d = (a3 * x**3 + b1 * x - y) / (3 * a3 * x * x + b1)
                        x -= d
                        if abs(d) < 1e-14:
                            break
                    return x

                out.append(("part straight, part cubed", back))
    return out
