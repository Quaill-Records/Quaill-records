"""python tests/check_phone.py   A phone's gyroscope against a robot's log: mounted anyhow, its clock set anyhow."""
import csv, io, math, random, sys, tempfile, zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from quaill.phone import compare, read_phone, render_phone

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print("ok   " if ok else "FAIL ", name, "" if ok else str(saw)[:300])


R = random.Random(3)
turns = []  # a drive of three minutes: (from, how long, rad/s)
t = 4.0
while t < 170:
    turns.append((t, R.uniform(1.5, 4), R.choice((-1, 1)) * R.uniform(0.3, 0.9)))
    t += turns[-1][1] + R.uniform(1, 5)


def rate(t):
    return sum(w * math.sin(math.pi * (t - a) / d) for a, d, w in turns if a < t < a + d)


log = [(i / 20, rate(i / 20) + R.gauss(0, 0.01)) for i in range(180 * 20)]
u = (0.36, -0.48, 0.8)  # the phone lies at an angle, and its clock started 41.7 s before
phone = [(i / 50, *(c * rate(i / 50 - 41.7) + 0.015 + R.gauss(0, 0.02) for c in u)) for i in range(240 * 50)]
said = lambda r: {k: r[k] for k in ("same", "steps", "stretches")}

r = compare(log, phone)
check("the same drive agrees", r["same"] and not r["steps"] and not r["stretches"] and abs(r["offset"] - 41.7) < 0.3, said(r))
a, d, w = turns[8]
r = compare([(t, 0.0 if a <= t <= a + d else x) for t, x in log], phone)
check("a turn that was set to zero is found, and where", len(r["stretches"]) == 1 and r["stretches"][0]["who"] == "phone" and abs(r["stretches"][0]["from"] - a) < 1, said(r))
r = compare([(t, x / 2 if a <= t <= a + d else x) for t, x in log], phone)
check("a turn that was halved is found", len(r["stretches"]) == 1 and abs(r["stretches"][0]["from"] - a) < 1.5, said(r))
r2 = compare([(t if t < 90 else t - 2, x) for t, x in log if not 90 <= t < 92], phone)
check("two seconds taken out are found, and how many", len(r2["steps"]) == 1 and abs(r2["steps"][0]["size"] - 2) < 0.25 and r2["steps"][0]["from"] - 1 < 90 < r2["steps"][0]["to"] + 1, said(r2))
other = [(i / 50, *(c * rate(200 - i / 37) for c in u)) for i in range(240 * 50)]
check("another drive isn't taken for this one", not compare(log, other)["same"])
check("a robot that never turns gives nothing to compare", not compare([(t, 0.0) for t, _ in log], phone)["same"])

# a drone that tilts around one axis almost all the time: the other two alone give no direction
from quaill.phone import rotation

M = ((0.36, 0.48, -0.8), (-0.8, 0.6, 0.0), (0.48, 0.64, 0.6))
tilt = [(i / 25, rate(i / 25) + R.gauss(0, 0.01), 0.04 * math.sin(i / 90) + R.gauss(0, 0.01), 0.02 * math.sin(i / 200) + R.gauss(0, 0.01)) for i in range(180 * 25)]
rode = [(t + 12.3, *(sum(m * x for m, x in zip(row, v)) + 0.01 + R.gauss(0, 0.02) for row in M)) for t, *v in tilt]
v = [[R.gauss(0, 1) for _ in range(200)] for _ in range(3)]
back = rotation([[sum(m * x for m, x in zip(row, c)) for c in zip(*v)] for row in M], v)
check("a rotation is found again", all(abs(back[i][j] - M[j][i]) < 1e-6 for i in range(3) for j in range(3)), back)
r = compare(tilt, rode)
check("tilting around one axis is enough", r["same"] and not r["steps"] and not r["stretches"], said(r))
r = compare([(t, *(x / 2 for x in v)) if a <= t <= a + d else (t, *v) for t, *v in tilt], rode)
check("and a halved turn shows", len(r["stretches"]) == 1 and abs(r["stretches"][0]["from"] - a) < 1.5, said(r))

# smaller by a share, a shake that is read unevenly, holes in the recordings
r = compare([(t, *(0.7 * x for x in v)) if a <= t <= a + d else (t, *v) for t, *v in tilt], rode)
check("a turn made 30% smaller shows", len(r["stretches"]) == 1 and abs(r["stretches"][0]["from"] - a) < 2 and 0.6 < r["stretches"][0]["share"] < 0.95, said(r))
shake = lambda t: rate(t) + (6 * math.sin(60 * t) if 60 < t < 75 else 0)
even, uneven = [(i / 100, shake(i / 100), 0.0, 0.0) for i in range(18000)], [(i / 200, shake(i / 200), 0.0, 0.0) for i in range(36000) if R.random() < 0.7]
r = compare(even, uneven)
check("a violent shake, with a third of the phone's readings lost, agrees", r["same"] and not r["steps"] and not r["stretches"] and r["close"] > 0.99, said(r) | {"close": r.get("close")})
hole = lambda s: [x for x in s if not a <= x[0] - (s[0][0] if s is rode else 0) <= a + 2]
r = compare(hole(tilt), rode)
check("a hole in the log is called a hole, not a contradiction", not r["steps"] and not r["stretches"] and len(r["silent"]) == 1 and abs(r["silent"][0]["from"] - a) < 0.3, said(r) | {"silent": r["silent"]})
check("and the text says so", "That is a gap in the log, not a contradiction." in render_phone({"log": "a", "phone_file": "b", "answer": "they agree", **r}))
r = compare(tilt, [x for x in rode if not a <= x[0] - 12.3 <= a + 2])
check("a hole in the phone's file accuses nobody", r["same"] and not r["steps"] and not r["stretches"] and not r["silent"], said(r))

slow = [(t, v[0], v[1] + 0.05, v[2]) for t, *v in tilt]  # it also turns slowly all the time: that is movement, not the phone's error
r = compare(slow, [(t + 3, *(sum(m * x for m, x in zip(row, v)) + e for row, e in zip(M, (0.02, -0.01, 0.015)))) for t, *v in slow])
check("a slow turn all through the drive isn't taken for the sensor's error", r["same"] and not r["steps"] and not r["stretches"] and max(abs(x - y[1]) for x, y in zip(r["log_rates"][1][50:1700], r["phone_rates"][50:1700]) if y) < 0.06, said(r))

# a whole PX4 log, whose turning rates are a list in one field
import struct

from quaill.phone import held_against

put = lambda kind, body: struct.pack("<Hc", len(body), kind) + body
ulg = b"ULog\x01\x12\x35\x01" + struct.pack("<Q", 0) + put(b"B", bytes(40)) + put(b"F", b"vehicle_angular_velocity:uint64_t timestamp;uint64_t timestamp_sample;float[3] xyz;")
ulg += put(b"A", b"\0" + struct.pack("<H", 0) + b"vehicle_angular_velocity")
flown = lambda edit: ulg + b"".join(put(b"D", struct.pack("<HQQ3f", 0, int(t * 1e6), int(t * 1e6), *edit(t, v))) for t, *v in tilt)
with tempfile.TemporaryDirectory() as td:
    f, g = Path(td) / "gyro.csv", Path(td) / "flight.ulg"
    f.write_text("time (ms),gyro x (rad/s),gyro y (rad/s),gyro z (rad/s)\n1,nan,0,0\n" + "".join(f"{t * 1000:.3f},{x:.5f},{y:.5f},{z:.5f}\n" for t, x, y, z in rode), encoding="utf-8")
    g.write_bytes(flown(lambda t, v: v))
    r = held_against(str(g), str(f))
    check("a PX4 log is held against a phone, whose table is in milliseconds", r["answer"] == "they agree" and abs(r["offset"]) < 0.2, r.get("why") or said(r))
    g.write_bytes(flown(lambda t, v: [0.0] * 3 if a <= t <= a + d else v))
    r = held_against(str(g), str(f))
    check("and a turn that was taken out of it shows", r["answer"] == "they disagree" and abs(r["stretches"][0]["from"] - a) < 1, r.get("why") or said(r))

with tempfile.TemporaryDirectory() as td:
    head = ["Time (s)", "Gyroscope x (rad/s)", "Gyroscope y (rad/s)", "Gyroscope z (rad/s)", "Absolute (rad/s)"]
    for sep, dot in ((",", "."), (";", ","), ("\t", ".")):
        s = io.StringIO()
        out = csv.writer(s, delimiter=sep)
        out.writerow(head)
        out.writerows([f"{x:.6e}".replace(".", dot) for x in (*row, 0.0)] for row in phone)
        f = Path(td) / "gyro.csv"
        f.write_text(s.getvalue(), encoding="utf-8")
        got = read_phone(str(f))
        check(f"a table with {sep!r} and decimal {dot!r} is read", len(got) == len(phone) and abs(got[500][3] - phone[500][3]) < 1e-5, got[:1])
    z = Path(td) / "export.zip"
    with zipfile.ZipFile(z, "w") as f:
        f.writestr("meta/time.csv", '"event","experiment time","system time"\n"START",0,1')
        f.writestr("Accelerometer.csv", "Time (s),Acceleration x (m/s^2)\n0,1\n")
        f.writestr("Gyroscope.csv", s.getvalue())
    check("the .zip of an app is read", len(read_phone(str(z))) == len(phone))
    (Path(td) / "no.csv").write_text("a,b\n1,2\n", encoding="utf-8")
    try:
        read_phone(str(Path(td) / "no.csv"))
        check("a table without a gyroscope is refused", False)
    except ValueError:
        check("a table without a gyroscope is refused", True)
text = render_phone({"log": "a", "phone_file": "b", "answer": "they disagree", **r2})
check("the text says how much is missing", "2.0 s are missing" in text or "1.9 s are missing" in text or "2.1 s are missing" in text, text)
sys.exit(bool(bad))
