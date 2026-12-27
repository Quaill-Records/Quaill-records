"""Was the motion planned in pieces (quaill/checks/seams.py)? Simulated hands and simulated policies; run: python tests/check_seams.py"""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from quaill.checks.seams import planned  # noqa: E402

NS = 1_000_000_000
bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


def hand(r, n, joints=6):
    """a hand: smooth moves of any length between places, with a tremor, counted in the steps of a sensor"""
    out, p = [], [r.uniform(-1, 1) for _ in range(joints)]
    while len(out) < n:
        q, k = [x + r.uniform(-0.5, 0.5) for x in p], r.randint(8, 70)
        for i in range(k):
            u = (i + 1) / k
            s = 10 * u**3 - 15 * u**4 + 6 * u**5
            out.append(tuple(round((a + (b - a) * s + r.gauss(0, 0.001)) * 652) / 652 for a, b in zip(p, q)))
        p = q
    return out[:n]


def policy(r, n, steps, jump=0.01, fade=0, joints=6):
    """a policy: the same kind of way, worked out in pieces of `steps`, each of them a little off where the last one ended"""
    way, off, old, out = hand(r, n, joints), [0.0] * joints, [0.0] * joints, []
    for i, v in enumerate(way):
        if i % steps == 0:
            old, off = off, [r.gauss(0, jump) for _ in range(joints)]
        w = min(1.0, (i % steps + 1) / fade) if fade else 1.0
        out.append(tuple(x + (1 - w) * a + w * b for x, a, b in zip(way[i], old, off)))
    return out


def rows(v, hz=30, late=0.0, r=random):
    return [(int((i / hz + r.uniform(0, late)) * NS), x) for i, x in enumerate(v)]


r = random.Random(4)
found = [planned(rows(hand(r, 900))) for _ in range(150)]
check("150 hands: never a beat", not any(found), [f for f in found if f][:2])
for steps in (8, 16, 50):
    got = [planned(rows(policy(r, 1500, steps))) for _ in range(20)]
    check(f"a policy with {steps} steps is found, with the right number", sum(bool(g) and g["steps"] % steps == 0 for g in got) >= 18, [g and g["steps"] for g in got])
got = planned(rows(policy(r, 1500, 16), late=0.01, r=r))
check("messages that come a little late don't matter", got and got["steps"] % 16 == 0, got)
sent_twice = [x for v in policy(r, 1500, 16) for x in (v, v)]
got = planned(rows(sent_twice, hz=60))
check("every command sent twice doesn't matter", got and got["steps"] % 16 == 0 and abs(got["seconds"] - got["steps"] / 30) < 0.05, got)
right = 0
for k in range(12):
    v = policy(r, 900, 16) + hand(r, 600) + policy(r, 900, 16)
    p = planned(rows(v))
    if p:
        off = sum(max(0, min(b, 50 * NS) - max(a, 30 * NS)) for a, b in p["without"]) / 20 / NS
        wrong = sum(b - a for a, b in p["without"]) / NS - 20 * off
        right += off > 0.8 and wrong < 12
check("a hand that takes over in the middle: the beat stops there", right >= 9, right)
slow = hand(r, 200)
between = [tuple(a + (b - a) * i / 10 for a, b in zip(x, y)) for x, y in zip(slow, slow[1:]) for i in range(10)]
check("a hand on a device of 10 messages a second, filled in to 100: too short a beat to be reported", planned(rows(between, hz=100)) is None, planned(rows(between, hz=100)))
check("too little, nothing, and a robot that stands still", planned([]) is None and planned(rows(hand(r, 40))) is None and planned(rows([(0.0, 1.0)] * 500)) is None)
check("messages at one and the same time", planned([(5, v) for v in hand(r, 300)]) is None)
hidden = [planned(rows(policy(r, 1500, 16, fade=16))) for _ in range(10)]
print(f"      known: pieces that are faded into each other are found in {sum(map(bool, hidden))} of 10")
wild = hand(r, 900)
wild[400] = tuple(1e9 for _ in wild[0])
check("one wild message is no beat", planned(rows(wild)) is None)
found = 0
for k in range(30):
    n, v = (8, 15, 30)[k % 3], hand(r, 600)
    found += bool(planned(rows([x for i, x in enumerate(v) if i % n] if k % 2 else [v[i - 1] if i and i % n == 0 else x for i, x in enumerate(v)])))
check("a hand, and a recorder that loses or repeats a message every 8, 15 or 30: at most one of 30", found <= 1, found)
def lines(points):
    return [tuple(a + (b - a) * i / 20 for a, b in zip(x, y)) for x, y in zip(points, points[1:]) for i in range(20)]


got = [planned(rows(lines(policy(r, 300, 1)[::3]), hz=60)) for _ in range(10)]
check("points of a plan with straight lines between them", sum(bool(g) and g["steps"] % 20 == 0 for g in got) >= 8, got[:3])
hidden = [planned(rows(lines(hand(r, 300)[::3]), hz=60)) for _ in range(10)]
print(f"      known: the same, with every point on one smooth path, is found in {sum(map(bool, hidden))} of 10")
print("\nseams ok" if not bad else f"\n{bad} FAILED")
sys.exit(1 if bad else 0)
