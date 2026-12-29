"""Did somebody hold a second arm that the robot copied?

People often move a robot arm by moving another one: the robot is sent what the arm in their hands measures. Three things
have to be in the log for that to be said, none of them a topic name:
1. two arms that are really measured: their force readings keep changing and their speeds fit their positions,
2. one repeats the other's motion, a little later,
3. the commands carry the first arm's own sensor jitter. Software that drives both arms, one later than the other, passes
   1 and 2; but it sends clean numbers, and the jitter only appears afterwards, in the arm. Or, when no such commands were
   recorded: the robot's motors push along with its motion and the first arm's don't, so something else moves that one.
And nothing else in the log may have moved the first arm before it moved, nor may its own motors be doing the work, and
some other arm in the log has to show its motors at work, or the force readings can't show that at all.

None of this shows who held the first arm. When the first arm measures force behind its gears and the robot doesn't, software
that moves the first arm with commands that were not recorded still looks like a person.
"""
from __future__ import annotations

import bisect
import math
import operator

from ..older import sumprod

NS = 1_000_000_000
JOINTS = "JointState"
ARM_TYPES = {JOINTS, "JointTrajectory", "Float64MultiArray"}
HZ = 50  # the grid the motions are compared on
MAX_LAG = 25  # grid steps: half a second either way
MIN_LAG = 1  # 20 ms: closer together, nobody can say which arm was first
MIN_MOVE = 0.02  # rad/s: slower is standing still
FORCE = 0.5  # share of messages in which the force reading changed
FITS = 0.8  # speed readings against the change of the positions
FOLLOWS = 0.8  # one arm's speed against the other's
JITTER = 0.8  # the commands' jitter against the first arm's
COPIED = 0.5  # share of the changed commands that repeat the first arm's reading to the last digit
REPEATS = 0.4  # of a second's motion may be left unexplained
MIN_ROWS = 100
MOST = 6000  # rows used for learning
BLOCK = 60 * HZ  # grid steps of motion judged together
REACH_NS = NS // 5  # a command repeats a reading at most this old
PUSH = 0.05  # rad/s: from here on friction shows which way a joint is pushed
WORKS = 0.6  # how well a joint's force follows the direction of its motion when its own motor moves it
OWN_WORK = 0.45  # from here on nobody is said to have held the arm
IDLE = 0.25  # and when something else moves it
ENOUGH = 2 * HZ  # samples of a joint in motion for that
FEW = 40  # enough to see its own motor at work, which is all that is asked when the commands already carry the arm's readings
Row = tuple  # (time, positions, speeds, forces, joint names)


def may_be_arm(schema_name: str | None) -> bool:
    return bool(schema_name) and schema_name.rsplit("/", 1)[-1] in ARM_TYPES


def _clean(v) -> tuple[float | None, ...]:
    return tuple(float(x) if isinstance(x, (int, float)) and x == x and abs(x) != float("inf") else None for x in v or ())


def _filled(rows: list[Row]) -> list[Row]:
    """a number that is missing in one message is taken from the message before"""
    last: list = [(), (), ()]
    out = []
    for t, *parts, names in rows:
        for k, v in enumerate(parts):
            if None in v:
                old = last[k] if len(last[k]) == len(v) else (0.0,) * len(v)
                v = tuple(o if x is None else x for x, o in zip(v, old))
            last[k] = v
        out.append((t, *last, names))
    return out


def arm_row(body) -> tuple | None:
    if not isinstance(body, dict):
        return None
    if body.get("points"):
        p = body["points"][0]
        return (_clean(p.get("positions")), (), (), ()) if isinstance(p, dict) else None
    if "position" in body and "effort" in body:
        return _clean(body["position"]), _clean(body.get("velocity")), _clean(body["effort"]), tuple(str(x) for x in body.get("name") or ())
    if isinstance(body.get("data"), (list, tuple)):
        return _clean(body["data"]), (), (), ()
    return None


def arm_rows(messages, time_of, skip) -> dict[str, list[Row]]:
    out: dict[str, dict[tuple, list[Row]]] = {}
    for m in messages:
        if m.data is None or not may_be_arm(m.schema_name) or m.topic.startswith("/quaill/") or skip(m):
            continue
        try:
            r = arm_row(m.body())
        except Exception:
            continue
        if r and len(r[0]) >= 2:
            out.setdefault(m.topic, {}).setdefault((len(r[0]), r[3]), []).append((time_of(m), *r))
    best = {}
    for topic, kinds in out.items():  # a gripper may share the topic with its arm, and an odd message must not hide the rest
        kind = max((k for k, rows in kinds.items() if len(rows) >= MIN_ROWS), key=lambda k: (k[0], len(kinds[k])), default=None)
        if kind:
            best[topic] = _filled(sorted(kinds[kind], key=lambda r: r[0]))
    return best


def arm_commands(rows: dict[str, list[Row]]) -> list[str]:
    """topics with four or more joints that moved: this log is about an arm"""
    return sorted(t for t, r in rows.items() if len(r[0][1]) >= 4 and any(max(abs(x - y) for x, y in zip(r[0][1], q[1])) > 0.01 for q in r[:: max(1, len(r) // 500)]))


def spans(seconds: set[int], start: int, end: int) -> list[tuple[int, int]]:
    """whole seconds as stretches; one second in between is a pause, not an end"""
    out: list[tuple[int, int]] = []
    for k in sorted(seconds):
        a, b = start + k * NS, min(end, start + (k + 1) * NS)
        if out and a - out[-1][1] <= NS:
            out[-1] = (out[-1][0], b)
        else:
            out.append((a, b))
    return out


def _corr(x, y) -> float:
    n = len(x)
    if n < 20:
        return 0.0
    mx, my = math.fsum(x) / n, math.fsum(y) / n
    x, y = [p - mx for p in x], [q - my for q in y]
    a, b = sumprod(x, x), sumprod(y, y)
    return sumprod(x, y) / math.sqrt(a * b) if a > 0 and b > 0 else 0.0


def measured(rows: list[Row]) -> bool:
    n = len(rows[0][1])
    if any(len(r[2]) != n or len(r[3]) != n for r in rows):
        return False
    if sum(a[3] != b[3] for a, b in zip(rows, rows[1:])) < FORCE * len(rows):
        return False
    fits = []
    k = max(1, round((len(rows) - 1) * (NS // 20) / max(1, rows[-1][0] - rows[0][0])))  # over 50 ms: from one message to the next a fast arm moves less than its sensor can tell
    speeds = [[0.0] * n]
    for r in rows:
        speeds.append([p + q for p, q in zip(speeds[-1], r[2])])
    for j in range(n):
        said = [((speeds[i + k + 1][j] - speeds[i + 1][j]) / k, (rows[i + k][1][j] - rows[i][1][j]) / max(1e-3, (rows[i + k][0] - rows[i][0]) / NS)) for i in range(len(rows) - k)]
        said = [(x, y) for x, y in said if abs(x) > MIN_MOVE][:MOST]  # at rest there is only noise
        if len(said) > 20:
            fits.append(_corr([x for x, _ in said], [y for _, y in said]))
    return sum(f >= FITS for f in fits) >= 2  # joints that hardly move don't fit, on a real arm either


def _speeds(rows: list[Row], start: int, n: int) -> list[tuple[float, ...] | None]:
    """on the grid: how fast each joint moved, over 100 ms around each point"""
    times, half, out = [r[0] for r in rows], NS // 20, []
    for i in range(n):
        t = start + i * NS // HZ
        p, q = bisect.bisect_right(times, t - half) - 1, bisect.bisect_right(times, t + half) - 1
        out.append(None if p < 0 or q <= p or t - times[q] > 3 * half else tuple((y - x) * NS / (times[q] - times[p]) for x, y in zip(rows[p][1], rows[q][1])))
    return out


def _follow(a, b, busy: list[int]) -> tuple[int, list[int], float] | None:
    """While arm a moved: (grid steps b was behind a, the joints that show it, how well). Negative when b was first."""
    width = len(a[busy[0]])
    best = {}

    def fit(lag, j):
        p = [(a[i][j], y[j]) for i in busy if 0 <= i + lag < len(b) and (y := b[i + lag])]
        return _corr([x for x, _ in p], [y for _, y in p])

    moved = [j for j in range(width) if sum(abs(a[i][j]) > MIN_MOVE for i in busy) >= HZ]
    few = busy[:: max(1, len(busy) // 600)]
    if len(few) < len(busy):  # a quick look first: most pairs of topics have nothing to do with each other
        near = 0
        for j in moved:
            look = [[(a[i][j], y[j]) for i in few if 0 <= i + lag < len(b) and (y := b[i + lag])] for lag in range(-MAX_LAG, MAX_LAG + 1, 5)]
            near += max(abs(_corr([x for x, _ in p], [y for _, y in p])) for p in look) >= FOLLOWS / 2
        if near < 2:
            return None
    for j in moved:
        c = {lag: fit(lag, j) for lag in range(-MAX_LAG, MAX_LAG + 1, 5)}
        top = max(c, key=lambda k: abs(c[k]))
        c.update({lag: fit(lag, j) for lag in range(top - 4, top + 5) if lag not in c})
        top = max(c, key=lambda k: abs(c[k]))
        best[j] = (top, abs(c[top]))
    good = sorted((best[j][0], j) for j in best if best[j][1] >= FOLLOWS)
    if len(good) < 2:
        return None
    return good[len(good) // 2][0], [j for _, j in good], sorted(best[j][1] for _, j in good)[len(good) // 2]


def _fourth(v: list[float]) -> list[float]:
    """what is left of a line of numbers when every smooth motion is taken out: the jitter"""
    return [v[i] - 4 * v[i + 1] + 6 * v[i + 2] - 4 * v[i + 3] + v[i + 4] for i in range(len(v) - 4)]


def carries_jitter(arm: list[Row], commands: list[Row], joints: list[int]) -> tuple[float, float]:
    """(share of the changed commands that repeat a reading of the arm exactly, how much of the arm's jitter is in them)"""
    times = [r[0] for r in arm]
    sent = [c for p, c in zip(commands, commands[1:]) if c[1] != p[1]][:MOST]
    if len(sent) < MIN_ROWS // 2:
        return 0.0, 0.0
    at = [bisect.bisect_right(times, c[0]) - 1 for c in sent]
    same = 0
    for c, i in zip(sent, at):
        while i >= 0 and times[i] > c[0] - REACH_NS:
            if all(abs(arm[i][1][j] - c[1][j]) < 1e-9 for j in joints):
                same += 1
                break
            i -= 1
    if same >= COPIED * len(sent):
        return same / len(sent), 1.0
    best = 0.0
    for back in range(0, 21):
        line = [(c, i - back) for c, i in zip(sent, at) if i >= back]
        got = [abs(_corr(_fourth([arm[i][1][j] for _, i in line]), _fourth([c[1][j] for c, _ in line]))) for j in joints]
        best = max(best, sorted(got)[len(got) // 2] if got else 0.0)
    return same / len(sent), best


def same_joints(a: Row, b: Row) -> list[int | None] | None:
    """for each joint of arm a the place of the same joint in b, by the names both give ("joint1", "left_joint1"); None when
    a name fits no joint or more than one"""
    x, y = (r[4] if len(r) > 4 and len(r[4]) == len(r[1]) else () for r in (a, b))
    if not x or not y:
        return None
    at = []
    for n in x:
        fit = [i for i, m in enumerate(y) if m == n] or [i for i, m in enumerate(y) if n and m.endswith(n)]
        at.append(fit[0] if len(fit) == 1 else None)
    known = [i for i in at if i is not None]
    return at if len(known) >= 4 and len(set(known)) == len(known) else None


def _pick(v, at) -> tuple[float, ...]:
    return tuple(0.0 if i is None else v[i] for i in at)


def _solve(A: list[list[float]], ys: list[list[float]]) -> list[list[float]] | None:
    """A w = y for every y; A is symmetric and positive"""
    n = len(A)
    L = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            s = A[i][j] - sum(p * q for p, q in zip(L[i][:j], L[j][:j]))
            if i == j:
                if s <= 0:
                    return None
                L[i][i] = math.sqrt(s)
            else:
                L[i][j] = s / L[j][j]
    out = []
    for y in ys:
        w = [0.0] * n
        for i in range(n):
            w[i] = (y[i] - sum(L[i][k] * w[k] for k in range(i))) / L[i][i]
        for i in reversed(range(n)):
            w[i] = (w[i] - sum(L[k][i] * w[k] for k in range(i + 1, n))) / L[i][i]
        out.append(w)
    return out


def own_work(rows: list[Row], speed, start: int, busy: list[int], joints: list[int], least: int = ENOUGH) -> float | None:
    """Do the arm's own motors move it? A motor has to push along with the motion to beat friction, on top of what it needs
    against gravity. How well each joint's force follows the direction of its motion with gravity taken out, the middle of
    the joints: near 1 for a driven arm, near 0 for one that something else moves. None when too little moved to tell."""
    times, got = [r[0] for r in rows], []
    moved = [j for j in range(len(rows[0][1])) if sum(abs(speed[i][j]) > MIN_MOVE for i in busy[::5]) > 5][:10]
    for j in joints:
        at = [i for i in busy if abs(speed[i][j]) > PUSH]
        up = sum(speed[i][j] > 0 for i in at)
        if len(at) < least or not 0.1 * len(at) <= up <= 0.9 * len(at):  # moved one way only: gravity would explain it too
            continue
        X, way, push = [], [], []
        for i in at:
            t = start + i * NS // HZ
            p, q = bisect.bisect_left(times, t - NS // 20), bisect.bisect_right(times, t + NS // 20)
            if q <= p:
                continue
            pos = rows[(p + q) // 2][1]
            X.append([1.0, *(f(pos[k]) for k in moved for f in (math.sin, math.cos))])
            way.append(math.tanh(speed[i][j] / PUSH))
            push.append(sum(r[3][j] for r in rows[p:q]) / (q - p))
        n, m = len(X), len(X[0]) if X else 0
        if n < least or max(push) == min(push):
            continue
        mean = [sum(c) / n for c in zip(*X)]
        X = [[1.0, *(a - b for a, b in zip(x[1:], mean[1:]))] for x in X]
        cols = list(zip(*X))
        A = [[sum(map(operator.mul, cols[a], cols[b])) for b in range(m)] for a in range(m)]
        for k in range(m):
            A[k][k] += 1e-6 * n
        w = _solve(A, [[sum(map(operator.mul, c, y)) for c in cols] for y in (way, push)])
        if w is None:
            continue
        left = [[v - sum(map(operator.mul, x, u)) for x, v in zip(X, y)] for u, y in zip(w, (way, push))]
        got.append(_corr(*left))
    return sorted(got)[len(got) // 2] if len(got) >= 2 else None


def _seconds(a, b, lag: int, joints: list[int], busy: list[int]) -> set[int]:
    """the seconds of this stretch in which the robot repeated the other arm's motion"""
    pairs = [(i, a[i], b[i + lag]) for i in busy if i + lag < len(b) and b[i + lag]]
    size = {j: sum(x[j] * y[j] for _, x, y in pairs) / s if (s := sum(x[j] ** 2 for _, x, _ in pairs)) else 0.0 for j in joints}
    left: dict[int, list[float]] = {}
    for i, x, y in pairs:
        t = left.setdefault((i + lag) // HZ, [0.0, 0.0])
        for j in joints:
            t[0] += (size[j] * x[j] - y[j]) ** 2
            t[1] += y[j] ** 2
    return {k for k, (off, moved) in left.items() if moved and off < REPEATS * moved}


def _moving(v) -> bool:
    return bool(v) and any(abs(x) > MIN_MOVE for x in v)


def held_arms(topics: dict[str, list[Row]], start: int, end: int) -> list[dict]:
    """every arm that somebody seems to have held: which robot arm copied it, through which commands, and in which seconds"""
    arms = [t for t, rows in topics.items() if rows[0][3] and measured(rows)]
    if len(arms) < 2:
        return []
    n = int((end - start) * HZ / NS) + 1
    speed = {t: _speeds(rows, start, n) for t, rows in topics.items()}
    out: dict[tuple[str, str], dict] = {}
    seen: dict[str, bool] = {}

    def motors_show(t) -> bool:
        """can this arm's force readings show a motor at work at all? Measured behind the gears they can't, whoever moves it"""
        if t not in seen:
            busy = [i for i, x in enumerate(speed[t]) if _moving(x)]
            parts = [busy[k : k + BLOCK] for k in range(0, len(busy), BLOCK)]
            seen[t] = any(abs(own_work(topics[t], speed[t], start, p, list(range(len(topics[t][0][1])))) or 0) >= OWN_WORK for p in parts[:: len(parts) // 8 + 1])
        return seen[t]

    for a in arms:
        width, at = len(topics[a][0][1]), {}
        for t in topics:
            if t != a and len(topics[t][0][1]) != width and (fit := same_joints(topics[a][0], topics[t][0])):
                at[t] = fit
        same_width = [t for t in topics if t != a and (t in at or len(topics[t][0][1]) == width)]
        if not any(t in arms for t in same_width):
            continue
        near_a = {t: [v and _pick(v, at[t]) for v in speed[t]] if t in at else speed[t] for t in same_width}
        busy = [i for i, x in enumerate(speed[a]) if _moving(x)]
        # judged a minute of the arm's own motion at a time: a person who takes over late in a long log counts as much as one at the start
        for k in range(0, len(busy), BLOCK):
            part = busy[k : k + BLOCK] if len(busy) - k >= 2 * HZ else busy[-2 * HZ :]
            if len(part) < HZ:
                continue
            behind = {t: _follow(speed[a], near_a[t], part) for t in same_width}
            robots = [t for t in same_width if t in arms and behind[t] and behind[t][0] >= MIN_LAG]
            if not robots:
                continue
            robot = max(robots, key=lambda t: behind[t][2])
            lag, joints, fit = behind[robot]
            near = set(part)
            t0, t1 = start + (part[0] - HZ) * NS // HZ, start + (part[-1] + HZ) * NS // HZ


            def between(t):
                rows = topics[t][bisect.bisect_left(topics[t], t0, key=lambda r: r[0]) : bisect.bisect_right(topics[t], t1, key=lambda r: r[0])]
                return [(r[0], _pick(r[1], at[t]), (), _pick(r[3], at[t]) if r[3] else ()) for r in rows] if t in at else rows

            own = between(a)
            sent = {}
            for c in same_width:
                if c in robots:
                    continue
                rows = [r for r in between(c) if (r[0] - start) * HZ // NS in near]
                same, jitter = carries_jitter(own, rows, joints)
                if same >= COPIED or jitter >= JITTER:
                    sent[c] = same
            if any(behind[c] and behind[c][0] <= -MIN_LAG for c in same_width if c not in sent):
                continue
            work = own_work(own, speed[a], start, part, joints, FEW if sent else ENOUGH)
            if work is None or abs(work) >= OWN_WORK:  # moved too little to say what moved it, or its own motors did (some robots report their force with the sign turned round)
                continue
            back = between(robot)
            if carries_jitter(own, back, joints)[0] >= COPIED:  # one arm, published twice
                continue
            if not sent:
                if abs(work) > IDLE or max(carries_jitter(own, back, joints)) >= COPIED:
                    continue
                there = [i for i in range(max(0, part[0] - HZ), min(n, part[-1] + HZ)) if _moving(near_a[robot][i])]
                pull = own_work(back, near_a[robot], start, there, joints)
                if pull is None or abs(pull) < WORKS:
                    continue
            if not any(motors_show(t) for t in sorted(arms, key=lambda t: t != robot) if t != a):  # then a second arm without work proves nothing
                continue
            via = max(sent, key=lambda c: sent[c]) if sent else ""
            h = out.setdefault((a, robot), {"arm": a, "robot": robot, "commands": via, "lag_s": lag / HZ, "fit": fit, "copied": sent.get(via, 0.0), "seconds": set()})
            h["seconds"] |= _seconds(speed[a], near_a[robot], lag, joints, part)
    # A relay that passes the readings on, forces included, looks like the arm itself; a robot arm can be published twice.
    best: dict[str, dict] = {}
    for h in out.values():
        if h["robot"] not in best or best[h["robot"]]["copied"] < h["copied"]:
            best[h["robot"]] = h
    done: dict[str, dict] = {}
    for h in best.values():
        if h["arm"] not in done or len(done[h["arm"]]["seconds"]) < len(h["seconds"]):
            done[h["arm"]] = h
    for h in done.values():
        h["moving"] = {i // HZ for i, x in enumerate(speed[h["robot"]]) if _moving(x)}
        h["seconds"] &= h["moving"]
    return list(done.values())
