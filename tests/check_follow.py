"""python tests/check_follow.py   Does the arm follow its commands in every episode the way it does in the others?"""
import math, random, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from quaill.checks.follow import follow, told

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print("ok   " if ok else "FAIL ", name, "" if ok else str(saw)[:300])


def batch(holes=(), change=lambda e, i, c: c, late=lambda e: 3, press=(), eps=12, n=300, joints=4):
    """an arm that is where it was sent three frames later, 2% short and with a little noise"""
    R, A, S, E = random.Random(4), [], [], []
    for e in range(eps):
        w = [[(R.uniform(5, 30), R.uniform(0.01, 0.06), R.uniform(0, 6)) for _ in range(3)] for _ in range(joints)]
        go = [[sum(a * math.sin(f * i + p) for a, f, p in w[j]) for j in range(joints)] for i in range(-20, n)]
        for i in range(n):
            s = [0.98 * go[20 + i - late(e)][j] + R.gauss(0, 0.05) for j in range(joints)]
            if e in press and 60 < i < 130:
                s[1] = min(s[1], 5.0)
            A.append(tuple(change(e, i, go[20 + i])))
            S.append(tuple(s))
            E.append(e)
    for i in holes:
        S[i] = ()
    return follow(A, S, E)


r = batch()
check("an arm that follows alike everywhere: nothing said", r and r["usual_lag"] == 3 and not told(r), r)
r = batch(holes=(0, 700, 701))
check("positions that weren't numbers, also the very first: no crash, nothing said", r and not told(r), r)
r = batch(change=lambda e, i, c: [x / 2 for x in c] if e == 5 else c)
check("commands stored at half the scale", {x[0] for x in r["scale"]} == {5} and all(1.9 < x[2] < 2.1 for x in r["scale"]) and "200% as far" in str(told(r)), r)
r = batch(change=lambda e, i, c: [c[0], c[1] + 15, *c[2:]] if e == 7 else c)
check("one joint with another zero", [x[:2] for x in r["zero"]] == [[7, 1]] and abs(r["zero"][0][2] + 14.7) < 0.5 and not r["scale"], r)
r = batch(late=lambda e: 9 if e == 2 else 3)
check("one episode that lags six frames more", r["delay"] == [[2, 6]] and "6 frames later" in str(told(r)), r)
r = batch(press=(4,))
check("an arm that presses on something for a while isn't accused", not told(r), r)
r = batch(change=lambda e, i, c: [x / 2 for x in c] if e < 5 else c)
check("nearly half of them different: no usual, no list, but the number is there", not r["scale"] and r.get("scale_many", 0) >= 5, r)
check("commands that are changes, not places: not judged", batch(change=lambda e, i, c: [math.cos(i / 7 + j) for j in range(len(c))]) is None)
check("too few episodes, no commands, other widths: not judged", batch(eps=4) is None and follow([], [], []) is None and follow([(1.0,)], [(1.0, 2.0)], [0]) is None)
from quaill.checks.follow import stands_still
from quaill.checks.mixed import other_unit

kept = []
real, follow = follow, lambda *rows: kept.append(rows)  # the rows of batch() themselves
batch()
follow, (A, S, E) = real, kept[0]
at = E.index(3)
check("an arm that moves all the time", stands_still(A, S, E, 30) == {}, stands_still(A, S, E, 30))
dead = [S[at + 100] if e == 3 and i >= at + 100 else s for i, (s, e) in enumerate(zip(S, E))]
x = stands_still(A, dead, E, 30)
check("its position stops for good while the commands go on: the episode and the frame", x == {3: (100, 200)}, x)
rest = [A[at + 100] if e == 3 and i >= at + 100 else a for i, (a, e) in enumerate(zip(A, E))]
check("HONEST: a long pause, commands and arm", stands_still(rest, dead, E, 30) == {})
late = [A[at + 60] if e == 3 and at + 60 <= i < at + 140 else a for i, (a, e) in enumerate(zip(A, E))]
wait = [S[at + 60] if e == 3 and at + 60 <= i < at + 150 else s for i, (s, e) in enumerate(zip(S, E))]
check("HONEST: a pause, and an arm that starts a moment later than its commands", stands_still(late, wait, E, 30) == {}, stands_still(late, wait, E, 30))
check("no positions at all", stands_still(A, [()] * len(A), E, 30) == {})

deg = [tuple(x * 4 for x in s) for s in S]
small = lambda which, by: [tuple(x * by for x in s) if e in which else s for s, e in zip(deg, E)]
check("HONEST: one unit, and an episode that goes half as far", other_unit(deg, E) == {} and other_unit(small({4}, 0.5), E) == {} and other_unit(small({4}, 0.05), E) == {}, other_unit(small({4}, 0.05), E))
check("two episodes in radians among degrees", sorted(other_unit(small({4, 9}, math.pi / 180), E)) == [4, 9])
rad = [tuple(math.radians(x) for x in s) for s in deg]
check("one in degrees among radians", list(other_unit([d if e == 2 else q for d, q, e in zip(deg, rad, E)], E)) == [2])
check("HONEST: an arm that hardly leaves zero", other_unit([tuple(x * (0.001 if j else 0.02) for j, x in enumerate(s)) if e == 4 else s for s, e in zip(deg, E)], E) == {})

print("\nfollow ok" if not bad else f"\n{bad} FAILED")
sys.exit(bool(bad))
