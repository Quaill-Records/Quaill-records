"""python tests/check_twins.py   Several gyroscopes and accelerometers in one aircraft have to feel the same."""
import math, pathlib, random, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.ardupilot import _sensors
from quaill.checks.twins import agree, reported
bad = 0
def check(n, ok, saw=""):
    global bad; bad += not ok; print("ok   " if ok else "FAIL ", n, "" if ok else str(saw)[:600])

R = random.Random(3)
def sensor(number, change=lambda t, v: v, size=60.0, base=0.0):
    """100 s, 25 readings a second, of an aircraft that turns this way and that; each sensor has noise and a small constant error of its own"""
    own = [R.gauss(0, 0.2) for _ in range(3)]
    return [(k * 40_000, *change(k / 25, [base + size * math.sin(k / 25 + c) + own[c] + R.gauss(0, 1.0) for c in range(3)])) for k in range(2500)]
def row(found):
    rows = []; reported(found, rows, lambda us: f"{us / 1e6:.0f} s"); return rows[0] if rows else None

one, two, three = sensor(0), sensor(1), sensor(2)
d = agree({"gyroscope": {0: one, 1: two}, "accelerometer": {0: sensor(0, size=5.0, base=9.8), 1: sensor(1, size=5.0, base=9.8)}})
check("untouched: they agree", d["gyroscope"]["places"] == [] and d["accelerometer"]["places"] == [] and row(d)[1] == "Yes" and "2 gyroscopes and 2 accelerometers" in row(d)[2], d)
halve = lambda t, v: [x / 2 for x in v] if 40 <= t < 45 else v  # noqa: E731
d = agree({"gyroscope": {0: sensor(0, halve), 1: two}}); p = d["gyroscope"]["places"]
check("one of them halved for five seconds: named, there and only there", len(p) == 1 and 38e6 < p[0]["from"] < 41e6 and 44e6 < p[0]["to"] < 46.5e6 and row(d)[1] == "Not everywhere" and "not a sign of a change" in row(d)[2], d)
d = agree({"gyroscope": {0: one, 1: sensor(1, halve), 2: three}})
check("of three, it says which one differs, and tells the place once", "Number 2 is the one" in row(d)[2] and row(d)[2].count(" apart from ") == 1, row(d))
d = agree({"gyroscope": {0: sensor(0, halve), 1: two}}); check("of two it doesn't say which", "Number" not in row(d)[2], row(d))
d = agree({"gyroscope": {0: sensor(0, halve), 1: sensor(1, halve)}}); check("known miss: both changed alike", not d["gyroscope"]["places"], d)
d = agree({"gyroscope": {0: [(t, 1e30, y, z) if t == 50_000_000 else (t, x, y, z) for t, x, y, z in one], 1: two}}); check("a single damaged reading is no place", not d["gyroscope"]["places"], d)
d = agree({"gyroscope": {0: [(t, math.nan, y, z) if t % 7 == 0 else (t, x, y, z) for t, x, y, z in one], 1: two}}); check("readings that are no number: no crash", d and not d["gyroscope"]["places"], d)
check("one sensor, or none: no answer and no row", agree({"gyroscope": {0: one}, "accelerometer": {}}) is None and row(None) is None)
d = agree({"gyroscope": {0: one[::25], 1: two[::25]}}); check("one reading a second is too few: nothing is named", d is None or not d["gyroscope"]["places"], d)
level = lambda number, change=lambda t, v: v: sensor(number, change, size=2.0, base=9.8)  # noqa: E731
shaken = lambda t, v: [x + R.gauss(0, 5) + (4.0 if int(t) % 7 == 0 else 0.0) for x in v]  # noqa: E731
d = agree({"accelerometer": {0: level(0), 1: level(1, shaken)}}); check("one of them shakes much more than the other, as on many aircraft: not named", not d["accelerometer"]["places"], d)
d = agree({"accelerometer": {0: level(0, halve), 1: level(1)}}); check("a halved accelerometer still is", len(d["accelerometer"]["places"]) == 1 and d["accelerometer"]["always"] is None, d)
d = agree({"accelerometer": {0: level(0), 1: level(1, lambda t, v: [x * 0.6 for x in v])}}); check("apart for the whole flight: can't tell, and says how far", d["accelerometer"]["always"] > 3 and not d["accelerometer"]["places"] and row(d)[1] == "Can't tell" and "for most of the flight" in row(d)[2], (d, row(d)))
d = agree({"gyroscope": {0: sensor(0, halve), 1: two}, "accelerometer": {0: level(0), 1: level(1, lambda t, v: [x * 0.6 for x in v])}}); check("one kind apart always, the other in one place: both are told", row(d)[1] == "Not everywhere" and "for most of the flight" in row(d)[2], row(d))
r = [{"TimeUS": k, **{n: 1.0 for n in ("GyrX", "GyrY", "GyrZ", "AccX", "AccY", "AccZ")}} for k in range(3)]
new, old = _sensors({"IMU": [{**x, "I": i} for x in r for i in (0, 1)]}), _sensors({"IMU": r, "IMU2": r, "IMU3": r})
check("both ways in which ArduPilot numbers its sensors are read, in degrees", sorted(new["gyroscope"]) == [0, 1] and sorted(old["gyroscope"]) == [0, 1, 2] and abs(new["gyroscope"][0][0][1] - math.degrees(1)) < 1e-9 and old["accelerometer"][2][0][1] == 1.0, (new, old))
print("\ntwins ok" if not bad else f"\n{bad} FAILED"); sys.exit(bool(bad))
