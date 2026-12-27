"""The plain-sentence answer (quaill/plain.py) on the demo logs: the headline must fit what was done to each log,
and no sentence may sound like an approval. Run: python tests/check_plain.py"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
from quaill.engine import run  # noqa: E402
from quaill.plain import counted, facts, merged, without  # noqa: E402

WANT = {
    "clean": "A person drove for 30.0 s", "hidden-teleop": "probably driving while the log says", "edit": "changed or is incomplete",
    "delete": "changed or is incomplete", "truncate": "changed or is incomplete", "move-human": "changed or is incomplete",
    "handover-back-missing": "unknown for", "gap": "unknown for 2 min", "crash": "unknown for 2 min", "clean-restart": "unknown for 2 min",
}
APPROVAL = re.compile(r"\b(verified|certified|approved|authentic|proven|guaranteed?|tamper-proof|compliant|trusted)\b", re.I)
bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


check("overlapping stretches are joined", merged([[5, 9], (1, 3), (2, 6), (12, 13)]) == [[1, 9], [12, 13]])
for name, want in WANT.items():
    d = facts(run(str(HERE / "demo-logs" / f"delivery-{name}.mcap"), "none"))
    words = " ".join([d["head"], d["sub"], *(" ".join(r) for r in d["rows"]), *d["cant"]])
    check(f"{name}: {d['head']}", want in d["head"] and not APPROVAL.search(words), words)
    inside = all(d["start"] <= a <= b <= d["start"] + d["total"] for k in ("person", "unknown", "hidden") for a, b in d[k])
    check(f"{name}: every stretch lies inside the log", inside)


def made(*rows):
    """a small log written here: (second, topic, type, content)"""
    import json
    import tempfile

    from mcap.writer import Writer

    p = Path(tempfile.mkdtemp()) / "made.mcap"
    with p.open("wb") as f:
        w = Writer(f)
        w.start()
        ids = {}
        for t, topic, kind, body in sorted(rows, key=lambda r: r[0]):
            if topic not in ids:
                ids[topic] = w.register_channel(topic=topic, message_encoding="json", schema_id=w.register_schema(name=kind, encoding="jsonschema", data=b"{}"))
            ns = int((1_790_000_000 + t) * 1e9) if t >= 0 else int((100 + t) * 1e9)
            w.add_message(channel_id=ids[topic], log_time=ns, publish_time=ns, data=json.dumps(body).encode())
        w.finish()
    return facts(run(str(p), "none"))


def mode(t, m):
    return t, "/quaill/control_mode", "quaill_msgs/ControlModeReport", {"stamp": {"sec": int(t), "nanosec": 0}, "mode": m}


drive = [(i / 10, "/cmd_vel", "geometry_msgs/Twist", {"linear": {"x": 0.3 + 0.1 * ((i * 7) % 11) / 11, "y": 0, "z": 0}, "angular": {"x": 0, "y": 0, "z": 0.1}}) for i in range(1200)]
told = [mode(t, 1) for t in range(121)]
drift = [(i / 10, "/joy", "sensor_msgs/Joy", {"axes": [0.0, 0.004 * (i // 200)], "buttons": [0] * 8}) for i in range(1200)]
d = made(*drive, *told, *drift)
check("a stick that nobody touches may drift", not d["person"], d["head"])
d = made(*drive, *told, *[(float(i), "/remote_dock/battery", "std_msgs/String", {"data": f"{24 - i * 0.01:.2f}"}) for i in range(1, 100)])
check("a battery is not a person, whatever its topic is called", not d["person"], d["head"])
d = made(*drive, mode(0, 1))
check("one report is not believed for two minutes", "unknown" in d["head"], d["head"])
for m in (5, 99):
    d = made(*drive, *[mode(t, m) for t in range(121)])
    check(f"mode {m} is not software", "unknown" in d["head"] and "neither" in d["sub"], d["head"] + d["sub"])
d = made(*[x for x in drive if not 40 <= x[0] < 70], *[mode(t, 4 if 40 <= t < 70 else 1) for t in range(121)])
check("the split agrees with the headline when nobody logged the person's commands", "a person 25%" in d["split"], d["split"])
d = made(*drive, (-5, "/odom2", "x/y", {"a": 1}))
check("a clock that was set late doesn't make a gap of 50 years", "unknown" not in d["head"] and d["total"] < 200 * 10**9, d["head"])
S = 10**9
check("time taken out of stretches", without([[0, 10], [20, 30]], [[5, 6], [9, 22], [40, 50]]) == [[0, 5], [6, 9], [22, 30]], without([[0, 10], [20, 30]], [[5, 6], [9, 22], [40, 50]]))
d = facts(run(str(HERE / "demo-logs" / "delivery-gap.mcap"), "none"))
check("missing time is never given to software", "unknown 20%" in d["split"] and "Anybody could have been driving" in d["rows"][1][2], (d["split"], d["rows"][1]))
check("the split says how it was counted", counted(True, 0, 100 * S, [[10 * S, 40 * S]], []) == "Counted by time over the whole recording, stops included: a person 30%, software 70%. A person drove once; the longest stretch without one was 1 min 00 s.", counted(True, 0, 100 * S, [[10 * S, 40 * S]], []))
stops = counted(True, 0, 100 * S, [[10 * S, 40 * S]], [], [(0, 20 * S), (90 * S, 100 * S)])
check("stops are left out when the driving is known", stops == "Counted by time while the robot was being driven (30.0 s, stops left out): a person 33%, software 67%. A person drove once; the longest stretch without one was 10.0 s of driving.", stops)
check("a short takeover is never rounded to nothing", "a person under 1%, software over 99%" in counted(True, 0, 1000 * S, [[0, S]], []))
check("unknown time isn't given to software", "a person 0%, software 40%, unknown 60%" in counted(True, 0, 100 * S, [], [[40 * S, 100 * S]]))
check("without reports nobody is called software", "no person found 50%" in counted(False, 0, 100 * S, [[0, 50 * S]], []))
d = facts(run(str(HERE / "demo-logs" / "delivery-truncate-nokey-nowitness.mcap"), "none"))
check("a cut log without a witness file says it can't see the cut", "cut short at the end" in d["rows"][0][2] or "changed or is incomplete" in d["head"], d["rows"][0])
print("\nplain answers ok" if not bad else f"\n{bad} FAILED")
raise SystemExit(1 if bad else 0)
