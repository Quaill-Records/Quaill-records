"""python tests/check_inner.py   Two records of one movement in one log: the turning, added up, has to give the attitude."""
import math, random, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from quaill.checks.closed import _times
from quaill.checks.inner import ROUGH, anew, held_together, misfits, reported

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print("ok   " if ok else "FAIL ", name, "" if ok else str(saw)[:300])


R = random.Random(4)
# a flight of 100 s that leans and turns all the time; the gyroscope has a small constant error, and is stored 50 times a second
rate = lambda t: (0.5 * math.sin(t), 0.4 * math.cos(1.3 * t), 0.3 * math.sin(0.4 * t))
q, turns, points = (1.0, 0.0, 0.0, 0.0), [], []
for i in range(100 * 200):
    t = i / 200
    if i % 4 == 0:
        turns.append((t, *(w + 0.01 + R.gauss(0, 0.005) for w in rate(t))))
    if i % 20 == 7:
        points.append((t, q))
    h = [w / 400 for w in rate(t + 1 / 400)]
    q = _times(q, (math.sqrt(1 - sum(x * x for x in h)), *h))

r = misfits(turns, points)
check("an honest flight fits itself", r and not r["places"] and r["usual"] < 0.2, r)
near = lambda r, a, b: bool(r and r["places"]) and all(a - 1 < p["from"] and p["to"] < b + 1 for p in r["places"])
r = misfits([(t, *(x / 2 for x in v)) if 50 <= t < 55 else (t, *v) for t, *v in turns], points)
check("halved turning rates are found, and where", near(r, 50, 55), r)
r = misfits([(t, *(x + R.gauss(0, 0.05) for x in turns[i - 1000][1:])) if 50 <= t < 52 else (t, *v) for i, (t, *v) in enumerate(turns)], points)
check("two seconds from elsewhere, with noise on top", near(r, 50, 52), r)
cut = lambda rows: [(t if t < 50 else t - 2, *v) for t, *v in rows if not 50 <= t < 52]
r = misfits(cut(turns), cut(points))
check("two seconds cut out, with every time corrected", near(r, 49.5, 50.5), r)
lean = _times((math.cos(0.1), math.sin(0.1), 0, 0), (1, 0, 0, 0))
r = misfits(turns, [(t, _times(p, lean)) if 50 <= t < 55 else (t, p) for t, p in points])
check("an attitude that was changed", bool(r and len(r["places"]) >= 2), r)
r = misfits(turns, [(t, _times(p, lean) if t >= 50 else p, 3) for t, p in points])
check("an attitude that jumps, and the autopilot didn't count a reset", near(r, 49.5, 50.5), r)
r = misfits(turns, [(t, _times(p, lean) if t >= 50 else p, 3 + (t >= 50)) for t, p in points])
check("the same jump, counted by the autopilot as a reset of its own, is no contradiction", r and not r["places"], r)
r = anew(turns, [(t, _times(p, lean) if t >= 50 else p, 3 + (t >= 50)) for t, p in points])
check("but it is mentioned, with its size", len(r) == 1 and 49.9 < r[0]["at"] < 50.2 and 10 <= r[0]["degrees"] <= 13, r)
check("a reset that moved nothing isn't", anew(turns, [(t, p, int(t / 20)) for t, p in points]) == [])
r = misfits([x for x in turns if not 50 <= x[0] < 52], points)
check("a hole in the recording is no contradiction", r and not r["places"], r)
turn = lambda a: (math.cos(a / 2), 0.0, 0.0, math.sin(a / 2))
compass = [(t, _times(turn(math.radians(min(10, max(0, (t - 50) * 5)))), p)) for t, p in points]
r = misfits(turns, compass)
check("a heading that the compass corrects slowly is no contradiction", r and not r["places"], r)
r = misfits(turns, [(t, _times(turn(math.radians(20 * (t > 50))), p)) for t, p in points])
check("nor is one that is set anew in one jump", r and not r["places"], r)
check("a sensor that sits another way round can't be compared", misfits([(t, z, x, y) for t, x, y, z in turns], points) is None)
check("too little to say", misfits(turns[:100], points[:10]) is None and misfits([], []) is None)
from quaill.checks.inner import flown

level = [(int(t * 1e5), 15 * t / 10, 40 * math.sin(t / 100), 15.0, 4 * math.cos(t / 100), 0) for t in range(2000)]  # 15 m/s for 200 s
f = flown(level)
check("level flight fits itself", f and not f["places"] and f["usual"] < 0.1, f)
f = flown([(t if t < 90e6 else t - 1_000_000, *v) for t, *v in level if not 90e6 <= t < 91e6])
check("a second cut out of level flight, every time corrected", f and len(f["places"]) == 1 and abs(f["places"][0]["metres"] - 15) < 1 and abs(f["places"][0]["from"] / 1e6 - 89.5) < 1.5, f)
f = flown([(t, x + 5 * (t > 90e6), *v[:3], int(t > 90e6)) for t, x, *v in level])
check("a position that the log says was set anew is none", f and not f["places"], f)
check("too little of a way", flown(level[:50]) is None and flown([]) is None)

# a robot on wheels, through a whole ROS 2 log
import sqlite3, struct, tempfile
from quaill.checks.inner import drives
from quaill.engine import run
from quaill.report import render_drove

T0, NS = 1_700_000_000 * 10**9, 10**9
x = y = a = 0.0
way = []
for i in range(60 * 50):
    t = i / 50
    v, w = 0.3 + 0.2 * math.sin(t / 3), 0.5 * math.sin(t / 5)
    way.append((t, x, y, a, v, 0.0, w))
    v, w = 0.3 + 0.2 * math.sin((t + 0.01) / 3), 0.5 * math.sin((t + 0.01) / 5)
    x, y, a = x + v / 50 * math.cos(a + w / 100), y + v / 50 * math.sin(a + w / 100), a + w / 50


def odom(t, x, y, a, v, s, w):
    return b"\0\1\0\0" + struct.pack("<iII", t // NS, t % NS, 5) + b"odom\0" + bytes(3) + struct.pack("<I", 5) + b"base\0" + bytes(3) + struct.pack("<85d", x, y, 0, 0, 0, math.sin(a / 2), math.cos(a / 2), *[0] * 36, v, s, 0, 0, 0, w, *[0] * 36)


def seen(rows, late=lambda t: 0.001, codes=("MOVEMENT_DISAGREES",)):
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        p = Path(td) / "a.db3"
        con = sqlite3.connect(p)
        con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)")
        con.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL, data BLOB NOT NULL)")
        con.execute("INSERT INTO topics VALUES (1, '/odom', 'nav_msgs/msg/Odometry', 'cdr', '')")
        con.executemany("INSERT INTO messages(topic_id, timestamp, data) VALUES (1, ?, ?)", [(T0 + round((t + late(t)) * NS), odom(T0 + round(t * NS), *v)) for t, *v in rows])
        con.commit()
        con.close()
        r = run(str(p), "none", "")
        return [f for f in r.format_findings if f.code in codes], render_drove(r)


f, text = seen(way)
check("ROS 2: an honest drive fits itself", not f and "added up" not in text and drives(way) and not drives(way)["places"], (f, text[:200]))
f, text = seen([(t if t < 30 else t - 2, *v) for t, *v in way if not 30 <= t < 32])
check("ROS 2: two seconds cut out, with the senders' times corrected too", len(f) == 1 and abs((f[0].t_start - T0) / NS - 29.7) < 1.5 and f[0].severity == "info" and "Also worth a look" in text and "added up" not in text[:400], (f, text[:300]))
f, text = seen([(t, *v[:3], 0.0, 0.0, 0.0) if 24 <= t < 27 else (t, *v) for t, *v in way])
check("ROS 2: speeds set to zero", len(f) == 1, f)
shift = [(t, v[0] + (0.1 if t > 20 else 0), v[1], v[2] + (0.08 if t > 40 else 0), *v[3:]) for t, *v in way]
check("small corrections, as a laser makes them, are honest", not drives(shift)["places"], drives(shift))
home = [(t, *((v[0] - way[1500][1], v[1] - way[1500][2], v[2] - way[1500][3]) if t >= 30 else v[:3]), *v[3:]) for t, *v in way]
turned = [(t, v[0] * math.cos(-way[1500][3]) - v[1] * math.sin(-way[1500][3]), v[0] * math.sin(-way[1500][3]) + v[1] * math.cos(-way[1500][3]), *v[2:]) if t >= 30 else (t, *v) for t, *v in home]
check("a position that is set back to zero is no contradiction", drives(turned) and not drives(turned)["places"], drives(turned))
odd = [(t, *v[:3], float("nan"), *v[4:]) if i % 100 == 50 else (t, *v) for i, (t, *v) in enumerate(way)]
check("numbers that are none are left out", drives(odd) and not drives(odd)["places"], drives(odd))
both = ("DROVE_ON", "MOVEMENT_DISAGREES")
f, text = seen([r for r in way if not 30 <= r[0] < 32], lambda t: 0.001 if t < 30 else -1.999, both)
check("ROS 2: only the log's times moved back over a cut: one sender and its wheels are enough", [x.code for x in f] == ["DROVE_ON"] and "about 2 s at" in f[0].message and "MAY HAVE BEEN CUT OUT" in text[:400], (f, text[:300]))
f, text = seen(way, lambda t: 0.001 if t < 30 else -1.999, both)
check("ROS 2: a clock that was set moves no robot", not f, f)
f, text = seen([r for r in way if not 30 <= r[0] < 31.5], lambda t: 0.001 if t < 20 else min(1.5, (t - 20) * 0.5) if t < 30 else 0.001, both)
check("ROS 2: a recorder that falls behind, loses some and catches up", not f, f)
corrected = [(t, v[0] + 0.05 * math.floor(t) * (math.floor(t) % 3 == 0), *v[1:]) for t, *v in way]
check("a place that is corrected from outside again and again isn't judged", not (d := drives(corrected)) or not d["places"], d)

us = lambda rows: [(int(r[0] * 1e6), *(r[1:] if len(r) > 2 else (r[1], 0))) for r in rows]
halved = [(t, *(x / 2 for x in v)) if 50 <= t < 52 or 80 <= t < 82 else (t, *v) for t, *v in turns]
S = {"gyro": us(halved), "att": us(points), "pos": []}
calm, hit = [(i * 10_000, 9.8) for i in range(10_000)], [(i * 10_000, 90.0 if i == 5010 else 9.8) for i in range(10_000)]
r = held_together(S, shaken=calm)
check("changed rates in calm flight stay a contradiction", len(r["places"]) >= 2 and not r["blows"], r)
r = held_together(S, shaken=hit)
check("the same with a blow of 9 g is put down to the blow, and so is what follows soon", not r["places"] and len(r["blows"]) >= 2 and r["blows"][0]["g"] == 9.2, r)
rows = [("Was the log changed after recording?", "Can't tell", "Not sealed.")]
head, sub = reported(r, rows, str, "The autopilot flew", "All the time.")
check("the report names the blow and accuses nobody", sub == "All the time." and rows[0][1] == "Can't tell" and rows[1][1] == "Except after a blow" and "9.2 g" in rows[1][2], (sub, rows))
r = held_together(S, shaken=[(t, 90.0 if t == 51_500_000 else 9.8) for t, _ in calm]); rows = []; reported(r, rows, str, "x", "y")
check("what was wrong more than a second before it hit something isn't the blow's doing, and the report says the order", r["places"] and r["places"][0].get("before_blow", 0) > 1.5 and "before the first blow" in rows[0][2], (r, rows))
r = held_together(S, shaken=[(t, 90.0 if t == 82_500_000 else 9.8) for t, _ in calm])
check("a blow later excuses nothing that came before it", bool(r["places"]) and min(p["from"] for p in r["places"]) < 53_000_000, r)
nudged = {"gyro": us(turns), "att": us([(t, _times(p, (math.cos(0.061), math.sin(0.061), 0, 0)) if t >= 50 else p) for t, p in points]), "pos": []}
a, b = held_together(nudged, shaken=calm), held_together(nudged, shaken=calm, bar=9.0)
check("7 degrees at once: a contradiction, but not where the autopilot is known to do that itself", a["places"] and not a["small"] and b["small"] and not b["places"], (a, b))
rows = []
check("and the report only mentions it", reported(b, rows, str, "x", "y") == ("x", "y") and rows[0][1] == "Nearly" and "isn't held against" in rows[0][2], rows)
still = {"gyro": us([(t, *(0.001 * x for x in v)) if 60 <= t < 70 else (t, *v) for t, *v in turns]), "att": us(points), "pos": []}
r = held_together(still, shaken=calm)
check("an autopilot that straightens itself out while the aircraft stands still is let alone", not any(61e6 < p["from"] < 69e6 for p in r["places"]), r)
r = held_together(still, shaken=[(t, a + 3 * math.sin(t / 7e4)) for t, a in calm])
check("but turning rates that were set to zero in flight aren't", any(59e6 < p["from"] < 70e6 for p in r["places"]), r)
rows = [("Was the log changed after recording?", "Can't tell", "Not sealed.")]
head, sub = reported({"usual": 0.05, "way": None, "places": [{"from": 50, "to": 52, "degrees": 9.1}]}, rows, str, "The autopilot flew", "All the time.")
check("the report calls it a place to look at, and changes no other answer", (head, sub) == ("The autopilot flew", "All the time.") and rows[0][1] == "Can't tell" and rows[1][1] == "Not everywhere" and "not a sign of a change" in rows[1][2], (sub, rows))

slow = lambda k: ([(t * k, *(x / k for x in v)) for t, *v in turns], [(t * k, p) for t, p in points])  # noqa: E731
check("a reading every 40 ms is enough, one every 80 ms isn't: no answer", misfits(*slow(2)) and misfits(*slow(4)) is None, (misfits(*slow(2)), misfits(*slow(4))))

wild = random.Random(4)
mad = {"gyro": us([(t, *v) if t < 25 else (t, *(wild.choice((-12, 12)) + 3 * x for x in v)) for t, *v in turns]), "att": us(points), "pos": []}
r = held_together(mad, shaken=calm)
check("a gyroscope that is disturbed for most of the flight is named from the start of it", r and r["places"] and all(p["why"] == "amount" for p in r["places"]) and 24e6 < r["places"][0]["from"] < 26.5e6, r and r["places"][:2])
r2 = held_together(mad, shaken=[(t, 60.0 if 25e6 < t < 40e6 else x) for t, x in calm])
check("a blow is no excuse for that", r2["places"] and not r2["blows"], r2["blows"][:2])
rows = []
reported(r, rows, str, "x", "y")
check("and the report says what is wrong with it", "even the amount of turning wrong" in rows[0][2], rows)
check("one that sits in another direction still gets no answer", misfits([(t, y, -x, z) for t, x, y, z in turns], points) is None)

rows = []; askew = {"gyro": us([(t, y, -x, z) for t, x, y, z in turns]), "att": us(points), "pos": [(int(t * 1e6), 0, 0, 0, 0, 0) for t, _ in points]}; r = held_together(askew, way=True, shaken=calm)
reported(r, rows, str, "x", "y")
check("speed and position fit, turning and attitude never do: that is no yes, and the reason is said", r["unsure"] > 1 and r["way"] is not None and rows[0][1] == "Can't tell" and "another direction" in rows[0][2] and "gives the position" in rows[0][2], (r["unsure"], r["way"], rows))

def turn(q, angle, axis):
    return _times((math.cos(angle / 2), *(math.sin(angle / 2) * x for x in axis)), q)  # seen from the ground
# a disturbed compass: the attitude is dragged round by 40 degrees within half a second, and the tilt goes along a little
drag = lambda t: min(max(t - 50, 0) / 0.5, 1)  # noqa: E731
pulled = {"gyro": us(turns), "att": us([(t, turn(turn(p, 0.7 * drag(t), (0, 0, 1)), 0.2 * drag(t), (1, 0, 0))) for t, p in points]), "pos": []}
r = held_together(pulled, shaken=calm)
check("a heading that is dragged along is named", any(p.get("why") == "heading" for p in r["places"]), r)
rows = []
reported(r, rows, str, "x", "y")
check("and the report says so", "disturbed compass" in rows[0][2], rows)
stepped = {**pulled, "att": us([(t, turn(turn(p, 0.7 * (t > 50), (0, 0, 1)), 0.2 * (t > 50), (1, 0, 0))) for t, p in points])}
r = held_together(stepped, shaken=calm)
check("the same in one step, as a cut leaves it, isn't put down to a compass", r["places"] and all(p.get("why") != "heading" for p in r["places"]), r)
lost = {"gyro": us([x for x in turns if not 49 < x[0] < 49.6]), "att": us([(t, turn(p, 0.2 * (t > 50.5), (1, 0, 0))) for t, p in points]), "pos": []}
r = held_together(lost, shaken=calm)
check("readings that are missing just before are named", any(p.get("why") == "readings" for p in r["places"]), r)
# an aircraft that shakes hard from 50 to 56 s, faster than 25 readings a second can show
jolts = [(50 + 0.15 * k + R.uniform(0, 0.03), R.choice((-1, 1)) * R.uniform(6, 9)) for k in range(40)]
wobble = lambda t: sum(size * max(0.0, 1 - abs(t - at) / 0.025) for at, size in jolts) if 49 < t < 57 else 0.0  # noqa: E731
q, few, seen = (1.0, 0.0, 0.0, 0.0), [], []
for i in range(100 * 400):
    t = i / 400
    if i % 16 == 0:
        few.append((t, rate(t)[0] + wobble(t), rate(t)[1] - 0.6 * wobble(t + 0.03), rate(t)[2]))
    if i % 40 == 7:
        seen.append((t, q))
    a, b = rate(t + 1 / 800), t + 1 / 800
    h = [x / 800 for x in (a[0] + wobble(b), a[1] - 0.6 * wobble(b + 0.03), a[2])]
    q = _times(q, (math.sqrt(1 - sum(x * x for x in h)), *h))
strict, fair = misfits(few, seen), misfits(few, seen, ROUGH)
check("shaking that the stored readings are too few for: not named, though the plain rule would", strict["places"] and not fair["places"], (strict["places"][:2], fair["places"][:2]))
for name, f in (("halved rates", lambda rows, p: [(t, *(x / 2 for x in v)) if 30 <= t < 35 else (t, *v) for t, *v in rows]), ("a cut", lambda rows, p: [(t if t < 30 else t - 2, *v) for t, *v in rows if not 30 <= t < 32])):
    r = misfits(f(few, 0), f(seen, 1) if name == "a cut" else seen, ROUGH)
    check(f"with the same allowance, {name} in a calm part still shows", any(28 < p["from"] < 36 for p in r["places"]), r)

print("\ninner ok" if not bad else f"\n{bad} FAILED")
sys.exit(bool(bad))
