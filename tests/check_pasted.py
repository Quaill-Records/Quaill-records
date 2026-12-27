"""python tests/check_pasted.py   A piece of a log copied over another piece: a noisy sensor never repeats itself."""
import random, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from quaill.checks.pasted import pasted, reported

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print("ok   " if ok else "FAIL ", name, "" if ok else str(saw)[:300])


R = random.Random(2)
real = [(i, *(round(R.gauss(0, 1), 5) for _ in range(6))) for i in range(5000)]
check("a noisy sensor: nothing said", not pasted(real))
x = pasted([(t, *(real[t - 2000][1:] if 3000 <= t < 3200 else v)) for t, *v in real])
check("200 readings put over another place: found, and both places", len(x) == 1 and (x[0]["from"], x[0]["to"], x[0]["first_from"], x[0]["readings"]) == (3000, 3199, 1000, 200), x)
check("a sensor that is stuck, or a robot that stands still", not pasted([(i, 0.0, 0.0, 9.81) for i in range(500)]) and not pasted([(i, i % 3, 0.0, 9.81) for i in range(500)]))
check("a sensor that is read twice each time", not pasted([(i, *real[i // 2][1:]) for i in range(5000)]))
check("too short to say", not pasted(real[:5]) and not pasted([]))
part = lambda cs: pasted([(t, *(real[t - 2000][c] if 3000 <= t < 3200 and c in cs else v[c - 1] for c in range(1, 7))) for t, *v in real])
check("only the turning copied, or only the acceleration", [q["what"] for q in part((1, 2, 3))] == ["turning"] and [q["what"] for q in part((4, 5, 6))] == ["acceleration"] and x[0]["what"] == "motion")
check("a block that the recorder wrote twice, times and all, is no copy", not pasted(real[:2000] + real[1500:2000] + real[2000:]))
still = [(i, *(R.choice((-0.01, 0.0, 0.01)) for _ in range(3)), *(R.choice((9.8, 9.81)) for _ in range(3))) for i in range(60000)]
check("a coarse sensor on a robot that stands still repeats itself by chance", not pasted(still))
check("readings that are missing or not numbers", not pasted([(i, None, None, None) for i in range(50)]) and not pasted([(i, *[float("nan")] * 6) for i in range(500)]))

# the same through a whole ROS 2 log
import sqlite3, struct, tempfile
from quaill.engine import run
from quaill.phone import turns_of
from quaill.report import render_drove

T0, NS = 1_700_000_000 * 10**9, 10**9


def imu(t, v):
    head = b"\0\1\0\0" + struct.pack("<iII", t // NS, t % NS, 9) + b"imu_link\0" + bytes(3)
    return head + struct.pack("<37d", 0, 0, 0, 1, *[0] * 9, *v[:3], *[0] * 9, *v[3:], *[0] * 9)


with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
    for name, readings in (("untouched", real), ("copied", [(t, *(real[t - 2000][1:] if 3000 <= t < 3200 else v)) for t, *v in real])):
        p = Path(td) / f"{name}.db3"
        con = sqlite3.connect(p)
        con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)")
        con.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL, data BLOB NOT NULL)")
        con.execute("INSERT INTO topics VALUES (1, '/imu', 'sensor_msgs/msg/Imu', 'cdr', '')")
        con.executemany("INSERT INTO messages(topic_id, timestamp, data) VALUES (1, ?, ?)", [(T0 + i * NS // 100, imu(T0 + i * NS // 100, v)) for i, *v in readings])
        con.commit()
        con.close()
        r = run(str(p), "none", "")
        f = [f for f in r.format_findings if f.code == "READINGS_COPIED"]
        text = render_drove(r)
        if name == "untouched":
            check("ROS 2, untouched", not f and "COPY" not in text, f)
            turns, where = turns_of(str(p))
            check("a robot without wheels: the phone is held against its own sensor", where == "/imu" and len(turns) == 5000 and turns[7][1:] == real[7][1:4], turns[:1])
        else:
            check("ROS 2, a copied piece is named at the top, with its time", len(f) == 1 and f[0].t_start == T0 + 30 * NS and "IS A COPY OF ANOTHER PART" in text[:600], text[:600])

rows = [("Was the log changed after recording?", "Can't tell", "Not sealed.")]
head, sub = reported(x, rows, str, "The autopilot flew", "All the time.")
check("in the report", head.startswith("A piece of this log is probably a copy") and "3000 to 3199" in sub and rows[0][1] == "Yes, probably" and rows[0][2].endswith("Not sealed."), (head, sub, rows))
check("nothing found: the report stays as it was", reported([], rows, str, "a", "b") == ("a", "b"))
print("\npasted ok" if not bad else f"\n{bad} FAILED")
sys.exit(bool(bad))
