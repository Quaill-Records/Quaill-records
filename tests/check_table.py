"""The table with one row for each log (quaill/table.py), and that no number contradicts a log's own control reports. Run: python tests/check_table.py"""
import contextlib
import csv
import io
import json
import pathlib
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from mcap.writer import Writer  # noqa: E402

from quaill import table  # noqa: E402
from quaill.cli import DEMO_CASES, main  # noqa: E402
from quaill.gen import generate  # noqa: E402

NS = 10**9
bad = 0


def say(ok, text, saw=""):
    global bad
    bad += not ok
    print("ok:  " if ok else "FAIL:", text, "" if ok else saw)


def quaill(*args):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = main([str(x) for x in args])
    return code, out.getvalue(), err.getvalue()


def rows(p):
    raw = pathlib.Path(p).read_bytes()
    return raw, list(csv.DictReader(io.StringIO(raw.decode("utf-8-sig"))))


def log(path, stick):
    """a minute of driving; stick: a joystick makes the commands from 20 s to 40 s"""
    with open(path, "wb") as f:
        w = Writer(f, use_chunking=False)
        w.start()
        joy, cmd = (w.register_channel(t, "json", w.register_schema(s, "jsonschema", b"{}")) for t, s in (("/joy", "sensor_msgs/msg/Joy"), ("/cmd_vel", "geometry_msgs/msg/Twist")))
        for k in range(1200):
            t = 17 * 10**17 + k * NS // 20
            hand = stick and 400 <= k < 800
            x = round(((k * 37) % 101) / 101, 3) if hand else 0.0
            w.add_message(joy, t, json.dumps({"axes": [x, x / 2], "buttons": [0]}).encode(), t)
            v = (0.8 * x, 0.6 * x / 2) if hand else (0.3 + 0.0137 * (k % 7) ** 0.5, 0.01 * (k % 11) ** 0.5)
            w.add_message(cmd, t + 500_000, json.dumps({"linear": {"x": v[0], "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": v[1]}}).encode(), t + 500_000)
        w.finish()


with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d:
    t = pathlib.Path(d)
    generate(str(t / "own.mcap"), "delivery", "hidden-teleop", True)
    code, out, _ = quaill("drove", "--json", t / "own.mcap")
    j = json.loads(out)
    say(j["control_reports"] and j["numbers"] is None and j["person_driving"] is None and j["facts"], "a log with its own control reports: no count that contradicts them", out[:600])
    out = quaill("drove", t / "own.mcap")[1]
    say("A PERSON WAS PROBABLY DRIVING WHILE THE LOG SAYS SOFTWARE WAS" in out and "06:00 - 06:19" in out and "no witness file" not in out, "its text says so at once, and nothing about a witness file that wasn't looked for", out[:900])
    say("NOT compared here" in out, "a witness file next to it: said that it wasn't used", out[:900])
    for defect, words in (("edit", "CHANGED OR IS INCOMPLETE"), ("gap", "UNKNOWN FOR 2 MIN"), ("cutoff", "Is part of the run missing? ")):
        generate(str(t / "x.mcap"), "delivery", defect, False)
        out = quaill("drove", t / "x.mcap")[1]
        say(words in out and "NOT compared" not in out and (defect != "cutoff" or "missing? No gap" not in out), f"planted defect '{defect}' is in the first answer", out[:1400])
    short = quaill(t / "x.mcap")
    say(short[0] == 0 and short[1].split("\nFile ")[0] == out.split("\nFile ")[0], "a log without a command word: the same as drove", short)
    say(quaill()[0] == 2 and "robot.mcap" in quaill()[1], "nothing given: two examples, and not exit code 0")
    code, _, err = quaill(t / "nosuch.mcap")
    say(code == 2 and "no such file" in err, "a name that isn't there: said so, not 'invalid choice'", err)
    with open(t / "map.mcap", "wb") as f:
        w = Writer(f, use_chunking=False)
        w.start()
        c = w.register_channel("/scan", "json", w.register_schema("sensor_msgs/msg/LaserScan", "jsonschema", b"{}"))
        for k in range(40):
            w.add_message(c, 17 * 10**17 + k * NS // 10, b"{}", 17 * 10**17 + k * NS // 10)
        w.finish()
    out = quaill("drove", t / "map.mcap")[1]
    say("CAN'T TELL" in out and "/scan" in out and "LaserScan" in out and "What would settle it" in out, "nothing to go by: what the log holds, and what would settle it", out)
    with open(t / "bare.mcap", "wb") as f:
        w = Writer(f, use_chunking=False)
        w.start()
        w.add_message(w.register_channel("/x", "json", 0), 17 * 10**17, b"{}", 17 * 10**17)
        w.finish()
    code, out, _ = quaill("drove", t / "bare.mcap")
    say(code == 0 and "/x" in out, "a topic that names no type: listed, no crash", out)
    logs = t / "logs"
    logs.mkdir()
    (t / "own.mcap").rename(logs / "own.mcap")
    log(logs / "=cmd,person.mcap", True)
    log(logs / "alone.mcap", False)
    (logs / "broken.mcap").write_bytes(b"not a log")
    code, out, err = quaill("drove", logs, "--csv", t / "all.csv")
    raw, r = rows(t / "all.csv")
    by = {pathlib.PurePath(x["log"]).name: x for x in r}
    say(code == 2 and len(r) == 4 and tuple(r[0]) == table.COLUMNS and b"\r" not in raw and "4 logs, 2 counted" in err, "a row for every log, also for the one that can't be read", (code, err, r))
    x = by["=cmd,person.mcap"]
    say(15 < float(x["person_s_seen"]) < 25 and 0.2 < float(x["person_share_seen"]) < 0.5 and x["person_share_at_most"] == "1.000" and x["person_stretches_seen"] == "1", "a person drove a third of the time: seen a third, at most all of it", x)
    x = by["alone.mcap"]
    say(float(x["person_share_seen"]) == 0 and x["person_share_at_most"] == "1.000" and float(x["software_s_seen"]) == 0 and float(x["cant_tell_s"]) > 50, "no trace of a person: that is can't tell, not software", x)
    say("verify" in by["own.mcap"]["why_not_counted"] and by["own.mcap"]["driven_s"] == "", "its own control reports: not counted, and why", by["own.mcap"])
    say("can't be read" in by["broken.mcap"]["why_not_counted"], "not a log: not counted, and why", by["broken.mcap"])
    say(all(float(x["driven_s"]) - sum(float(x[k]) for k in ("person_s_seen", "software_s_seen", "cant_tell_s")) < 0.01 for x in r if x["driven_s"]), "the three times add up to the time driven")
    before = (t / "all.csv").read_bytes()
    quaill("drove", logs, "--csv", t / "all.csv")
    say((t / "all.csv").read_bytes() == before, "the same logs give the same table, written over its own kind")
    keep = (logs / "alone.mcap").read_bytes()
    code, _, err = quaill("drove", logs / "alone.mcap", "--csv", logs / "alone.mcap")
    say(code == 2 and (logs / "alone.mcap").read_bytes() == keep and "left as it is" in err, "a file that isn't such a table is never written over", err)
    say(quaill("drove", logs / "alone.mcap", "--csv", t / "no" / "x.csv")[0] == 2, "a folder that isn't there: said before the work, not after")
names = [tuple(str(c[k]) for k in ("scenario", "defect", "witness", "pubkey", "container", "point_at")) + (e,) for c in DEMO_CASES for e in c["encodings"]]
say(len(names) == len(set(names)), "no two cases of the demo write to the same place: they run at the same time")
flight = {"motors_on_ns": 100 * NS, "person_ns": 30 * NS, "autopilot_ns": 50 * NS, "other_computer_ns": 10 * NS, "unknown_ns": 10 * NS, "plain": {"start": 17 * 10**17}, "sha256": "ab"}
x = table.row("flight", "f.ulg", flight)
say((x["software_s_seen"], x["cant_tell_s"], x["person_share_seen"], x["person_share_at_most"]) == (60, 10, 0.3, 0.4), "a flight: another computer counts as software, unknown widens the range", x)
say(table.row("flight", "f.ulg", flight | {"motors_on_ns": 0})["why_not_counted"] == "the motors were never on", "a flight on the ground isn't counted")
say([table._cell(x) for x in ("=1+1", "@a", "-2", "a\nb", None, 0.5)] == ["'=1+1", "'@a", "'-2", "a b", "", "0.500"], "a name can't become a formula or a new row")
print("\ntable ok" if not bad else f"\n{bad} FAILED")
raise SystemExit(bool(bad))
