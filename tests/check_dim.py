"""python tests/check_dim.py  A person's hands under a curve, on a keyboard, and through a leader arm whose commands were changed"""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from quaill.checks.armdim import gathers
from quaill.checks.stickgrid import stick_steps
from quaill.checks.trace import trace_vectors

bad = 0


def check(what, ok, seen=""):
    global bad
    bad += not ok
    print("ok:" if ok else "FAIL:", what, "" if ok else seen)


r = random.Random(4)
want, goal, v = [], 0.0, 0.0
for i in range(12000):  # where somebody wants the speed to go
    if i % r.choice([40, 70, 110]) == 0:
        goal = r.choice([0, r.uniform(-1, 1), r.uniform(-1, 1), 1])
    v += max(-0.04, min(0.04, 0.3 * (goal - v)))
    want.append(v)


def pad(x, dead=0.1):
    b = max(-1.0, min(1.0, round(1.05 * x * 127) / 127))
    return 0.0 if abs(b) <= dead else math.copysign((abs(b) - dead) / (1 - dead), b)


def seen(line, top=0.8):
    cmds = [(i * 50_000_000, (top * x, 0.0, 0.0, 0.0, 0.0, 0.0)) for i, x in enumerate(line)]
    return stick_steps(trace_vectors({"/a": cmds})).get("/a")


stick = [pad(x) for x in want]
for name, bend in (("squared", lambda y: y * y), ("cubed", lambda y: y**3), ("35% cubed", lambda y: 0.35 * y**3 + 0.65 * y)):
    hit = seen([math.copysign(bend(abs(x)), x) for x in stick])
    check(f"a stick behind a curve, {name}", hit and (name == "squared" or len(hit) > 3 and f"({name})" in hit[3]), hit)  # squares are whole numbers again
# a pilot who never pushes the stick to its stop, and curves that are on no list
for name, push, bend in (("to the power of 1.7", 0.8, lambda y: y**1.7), ("62% cubed", 0.6, lambda y: 0.62 * y**3 + 0.38 * y), ("30% cubed", 0.7, lambda y: 0.3 * y**3 + 0.7 * y)):
    line = [math.copysign(bend(abs(x)), x) for x in (pad(push * w) for w in want)]
    hit = seen(line)
    check(f"a curve that isn't one of the usual ones, stick pushed to {push:.0%}: {name}", hit and len(hit) > 3 and "curve" in hit[3], hit)
ramp, last = [], 0.0
for i in range(150):  # from speed to speed in smooth ramps, as planners do
    goal, n = r.choice([0.0, 1.0, r.uniform(-1, 1)]), r.randint(10, 90)
    ramp += [last + (goal - last) * (3 * s * s - 2 * s**3) for s in ((k + 1) / n for k in range(n))]
    last = goal
for name, line in (
    ("smooth ramps", ramp),
    ("speeds that grow with the square of the time", [(k % 60 / 60) ** 2 * (1 if k // 60 % 3 else 0.5) for k in range(6000)]),
    ("any speeds", want),
    ("any speeds with noise", [x + r.gauss(0, 0.0015) for x in want]),
    ("speeds rounded to 0.01, with noise", [round(x, 2) + r.gauss(0, 0.001) for x in want]),
    ("a list of 50 speeds, squared", [math.copysign((round(abs(x) * 50) / 50) ** 2, x) for x in want]),
    ("a planner, with a person for a quarter of the time", [stick[i] + (r.gauss(0, 0.001) if stick[i] else 0) if i // 400 % 4 == 0 else 0.5 * math.sin(i / 53) + 0.3 for i in range(len(want))]),
):
    check(f"honest: {name}", not seen(line), seen(line))

keys, speed = [], 0.5
for up in (1, 1, 1, 0, 0, 1, 1, 0, 1):
    keys += [speed] * r.randint(8, 90) + [0.0] * r.randint(3, 30)
    speed *= 1.1 if up else 0.9
hit = seen(keys)
check("the usual keyboard program, its speed keys pressed", hit and "keyboard" in hit[-1], hit)
check("a program that speeds up by 10% like a clock is none", not seen([0.1 * 1.1 ** (i // 20) for i in range(400)]))

STEP = 360 / 4096
J = 6
lead, led = [], []
place = [0.0] * J
aim = [0.0] * J
arm = [0.0] * J
for i in range(9000):
    if i % 45 == 0:
        aim = [r.uniform(-60, 60) for _ in range(J)]
    place = [p + 0.06 * (a - p) for p, a in zip(place, aim)]
    lead.append([round((p + r.gauss(0, 0.05)) / STEP) * STEP for p in place])
    arm = [s + 0.35 * (a - s) for s, a in zip(arm, lead[-1])]
    # it sags under its own weight, more in some places than in others
    led.append(tuple(round((s + 2 * math.sin(s / 15 + j)) / STEP) * STEP for j, s in enumerate(arm)))
rows = lambda f: [tuple(f(x) for x in a) for a in lead]  # noqa: E731
check("a leader arm with noise on top", gathers(rows(lambda x: x + r.gauss(0, 0.3 * STEP)), led) == {"joints": J, "of": J, "changed": True}, gathers(rows(lambda x: x + r.gauss(0, 0.3 * STEP)), led))
check("smoothed over three frames", bool(gathers([tuple(sum(lead[max(0, min(len(lead) - 1, i + d))][j] for d in (-1, 0, 1)) / 3 for j in range(J)) for i in range(len(lead))], led)))
check("commands that nobody touched aren't called changed", gathers(rows(float), led) == {"joints": J, "of": J, "changed": False}, gathers(rows(float), led))
check("more noise hides it", gathers(rows(lambda x: x + r.gauss(0, STEP)), led) is None)
check("honest: commands that lie anywhere", gathers(rows(lambda x: x + r.uniform(-1, 1)), led) is None)
check("honest: commands made from the arm's own readings", gathers([tuple(x + r.gauss(0, 0.1 * STEP) for x in led[min(len(led) - 1, i + 3)]) for i in range(len(led))], led) is None)
after = [led[min(len(led) - 1, i + 1)] for i in range(len(led))]
check("honest: the next reading, averaged over three frames", gathers([tuple(sum(after[max(0, min(len(led) - 1, i + d))][j] for d in (-1, 0, 1)) / 3 for j in range(J)) for i in range(len(led))], led) is None)
check("honest: readings that were only rounded to 0.1", gathers([tuple(round(x, 1) for x in a) for a in lead], [tuple(round(x, 1) for x in s) for s in led]) is None)
check("too little to go by", gathers([], []) is None and gathers(rows(float)[:200], led[:200]) is None)
print("dim ok" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
