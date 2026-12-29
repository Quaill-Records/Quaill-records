"""Is time missing from an arm's recording (quaill/checks/gaps.py)? A simulated arm with a perfect clock, and the same one with frames lost. Run: python tests/check_gaps.py"""
import math
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from quaill.checks.gaps import double_steps, jumps_on_paper, missing_time, rhythm  # noqa: E402
from quaill.lerobot import _missing_lines  # noqa: E402

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


def arm(r, n=600, joints=6, noise=0.02):
    """smooth moves of all joints, with an encoder's noise"""
    waves = [[(r.uniform(5, 25), r.uniform(0.02, 0.08), r.uniform(0, 6.3)) for _ in range(3)] for _ in range(joints)]
    return [tuple(sum(a * math.sin(w * t + p) for a, w, p in j) + r.gauss(0, noise) for j in waves) for t in range(n)]


def judged(runs):
    return missing_time([x for v in runs for x in v], [i for i, v in enumerate(runs) for _ in v])


r = random.Random(4)
runs = [arm(r) for _ in range(20)]
d = d0 = judged(runs)
check("nothing lost: none found, in thousands of frames where it could be seen", d["answer"] == "none found" and d["double_steps"] == 0 and d["visible"] > 3000, d)
d = judged([[x for x in v if r.random() > 0.05] for v in runs])
check("one frame in twenty lost", d["answer"] == "missing" and d["double_steps"] > 100 and len(d["episodes"]) == 20, (d["answer"], d["double_steps"], d["visible"]))
d = judged([[x for i, x in enumerate(v) if i % 17 != 16] for v in runs])
check("a wait after every 16 frames: the rhythm is found", d["answer"] == "missing" and d["every"] == 16 and d["on_the_beat"] == d["double_steps"], (d["every"], d["on_the_beat"], d["double_steps"]))
check("and said in words", "rhythm of 16 frames" in "\n".join(_missing_lines({"missing_time": d, "episode_count": 20})), _missing_lines({"missing_time": d, "episode_count": 20}))
v = runs[0]
found = double_steps([x for i, x in enumerate(v) if i != 300])[0]
many = [arm(r, 300) for _ in range(150)]
d = judged([[x for x in v if r.random() > 0.08] if 60 <= i < 90 else v for i, v in enumerate(many)])
check("30 bad episodes among 150 don't drown", d["answer"] == "missing" and d["among"] == 30 and min(d["episodes"]) >= 60 and max(d["episodes"]) < 90 and "30 of the 150" in _missing_lines({"missing_time": d})[1], (d["answer"], d["among"], _missing_lines({"missing_time": d})[1][:90]))
check("150 good ones", judged(many)["answer"] == "none found")
check("one lost frame alone proves nothing", judged([[x for i, x in enumerate(v) if i != 300], *runs[1:]])["answer"] == "none found", found)
check("the arm speeds up and stays fast: no gap", not double_steps([tuple((t if t < 200 else 2.5 * t - 300) * k for k in (1.0, 0.7, -0.4, 1.3)) for t in range(400)])[0])
check("one joint alone jumps: a bad sensor, no gap", not double_steps([tuple(x + (30 if j == 2 and i >= 300 else 0) for j, x in enumerate(p)) for i, p in enumerate(v)])[0])
check("an arm that stands still: can't tell", judged([[(1.0, 2.0, 3.0, 4.0)] * 500])["answer"] == "can't tell")
check("too short, empty, no positions", missing_time([], []) is None and missing_time([()] * 50, [0] * 50) is None and judged([v[:20]])["answer"] == "can't tell")
check("a column with a different number of joints halfway doesn't crash", missing_time([*v[:200], *[x[:4] for x in v[200:]]], [0] * 600)["answer"] in ("none found", "can't tell"))
check("thousands of double steps don't overflow", rhythm([16 * i for i in range(4000)]) == (16, 4000), rhythm([16 * i for i in range(4000)]))
check("frames at random have no rhythm", sum(rhythm([r.randrange(3, 600) for _ in range(30)]) is not None for _ in range(100)) == 0)
check("nothing cut: no leap", not d0["leaps"], d0["leaps"])
cut = judged([v[:200] + v[260:], *runs[1:]])
check("a piece cut out of one episode: which one, and where", cut["leaps"] == [(0, 199)], cut["leaps"])
check("said in words, without blame", "episode 0, frame 199" in "\n".join(_missing_lines({"missing_time": cut})) and "may be" in "\n".join(_missing_lines({"missing_time": cut})))
glitch = judged([[tuple(x + 90 for x in p) if i == 200 else p for i, p in enumerate(v)], *runs[1:]])
check("one wild reading that goes back is no cut", not glitch["leaps"], glitch["leaps"])


def turned(runs, how):
    """the arm plus its hand's rotation, turning about one axis, written as a robot would"""
    out = []
    for v in runs:
        w, start, ax = r.uniform(0.02, 0.05), r.uniform(0, 6), (0.77, 0.58, 0.27)
        rows = []
        for t, p in enumerate(v):
            g = (start + w * t) % (2 * math.pi)
            g = g - 2 * math.pi if g > math.pi else g
            rows.append((*p, *{"vector": [x * g for x in ax], "one axis": [g, 0.0, 0.0], "quaternion": [math.cos(g / 2), *(x * math.sin(g / 2) for x in ax)], "degrees": [math.degrees(g), 3.0, 4.0]}[how], 1.0))
        out.append(rows)
    return out


for how, columns in (("vector", {6, 7, 8}), ("one axis", {6, 7, 8}), ("quaternion", {6, 7, 8, 9}), ("degrees", {6})):
    whole = turned(runs, how)
    d = judged(whole)
    check(f"a hand that turns all the way round ({how}): nothing missing, no leap", d["answer"] == "none found" and not d["leaps"] and jumps_on_paper(whole) == columns, (d["answer"], d["leaps"][:3], jumps_on_paper(whole)))
    d = judged([whole[0][:200] + whole[0][260:], *whole[1:]])
    check(f"and a piece cut out is still found ({how})", d["leaps"] == [(0, 199)], d["leaps"])
    d = judged([[x for x in v if r.random() > 0.05] for v in whole])
    check(f"and lost frames are ({how})", d["answer"] == "missing", (d["answer"], d["double_steps"], d["visible"]))
check("ordinary joints are never left out, not even when cut", not jumps_on_paper([v[:200] + v[260:] for v in runs]), jumps_on_paper([v[:200] + v[260:] for v in runs]))
late = [[v[(i * 6 // 10) * 10 // 6] for i in range(len(v))] for v in runs]  # the arm is read 18 times a second, the dataset says 30
d = judged(late)
check("a position that is read too seldom isn't missing time", d["answer"] != "missing" and 0.3 < d["stuck"] < 0.5 and not d["leaps"], (d["answer"], d["double_steps"], d["visible"], d["stuck"]))
check("and is said, with how often it was read", "18 times" in "\n".join(_missing_lines({"missing_time": d, "fps": 30})), _missing_lines({"missing_time": d, "fps": 30}))
check("an ordinary arm has no old readings", d0["stuck"] == 0, d0["stuck"])
slow = [[tuple(round(x / 20) for x in p) for p in v] for v in runs]
check("a coarse encoder that often repeats isn't blamed", judged(slow)["stuck"] < 0.05, judged(slow)["stuck"])
def filled(v, n, how):
    """only every n-th reading is true; the others are put between them"""
    y, out = v[::n], []
    for i in range(1, len(y) - 2):
        for k in range(n):
            f = k / n
            out.append(tuple(b + f * (c - b) if how == "line" else b + 0.5 * f * (c - a + f * (2 * a - 5 * b + 4 * c - e + f * (3 * (b - c) + e - a))) for a, b, c, e in zip(y[i - 1], y[i], y[i + 1], y[i + 2])))
    return out


for n, how in ((2, "line"), (3, "line"), (5, "line"), (2, "curve"), (3, "curve")):
    d = judged([filled(v, n, how) for v in runs])
    said = "\n".join(_missing_lines({"missing_time": d, "fps": 30}))
    check(f"readings filled in on a {how}, one true in {n}", d["stretched"] == n and f"about {30 / n:g} times" in said and d["answer"] != "none found", (d["stretched"], d["answer"], said))
check("an ordinary arm has no filled-in readings", d0["stretched"] == 0 and "FILLED" not in "\n".join(_missing_lines({"missing_time": d0, "fps": 30})), d0["stretched"])
check("nor has one that is read too seldom", judged(late)["stretched"] == 0, judged(late)["stretched"])
from quaill.checks.mixed import mixed  # noqa: E402

STEP = 0.0879
arm = [[tuple(round(x / STEP) * STEP for x in p) for p in v] for v in runs]


def sorted_out(eps):
    return mixed([p for v in eps for p in v], [k for k, v in enumerate(eps) for _ in v])


d = sorted_out(arm)
check("one arm: no episode stands out", d and not d["other"] and not d["none"], d)
d = sorted_out([*arm[:-1], [tuple(x * 1.005 for x in p) for p in arm[-1]]])
check("an episode from an arm calibrated half a percent differently", d and d["other"] == [len(arm) - 1] and not d["none"], d)
d = sorted_out([*arm[:-1], runs[-1]])
check("an episode that no sensor read", d and d["none"] == [len(arm) - 1] and not d["other"], d)
check("without steps anywhere, no answer", sorted_out(runs) is None, sorted_out(runs))
short = [[p for i, p in enumerate(v) if i % 17 != 9] for v in runs]
ask = lambda eps: missing_time([p for v in eps for p in v], [k for k, v in enumerate(eps) for _ in v])
a, b = ask(short), ask([[()] + short[0][1:], short[1][:60] + [()] + short[1][61:], *short[2:]])
near = lambda x, y: len(set(x) & set(y)) >= 0.8 * len(x)
check("a reading that wasn't a number, in the first frame or later, hides nothing, and the frames keep their numbers", a["answer"] == b["answer"] == "missing" and b["of"] == a["of"] and near(a["episodes"][1], b["episodes"][1]) and max(b["episodes"][1]) > 100, (a["answer"], b["answer"], a["episodes"].get(1), b["episodes"].get(1)))
print("\ngaps ok" if not bad else f"\n{bad} FAILED")
sys.exit(bool(bad))
