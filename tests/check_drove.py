"""`quaill drove`: the plain answer for an ordinary log. Run: python tests/check_drove.py"""
import json
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from mcap.writer import Writer

NS = 1_000_000_000
bad = 0


def write(path, kind):
    """60 s: a planner drives; with kind stick / no stick a person takes over from 20 to 32 s through a gamepad"""
    twist = lambda f, w: json.dumps({"linear": {"x": f, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}).encode()
    with open(path, "wb") as fh:
        w = Writer(fh)
        w.start()
        ch = {}
        for topic, name in (("/nav", "geometry_msgs/msg/Twist"), ("/pad", "geometry_msgs/msg/Twist"), ("/motors", "geometry_msgs/msg/Twist"), ("/device", "sensor_msgs/msg/Joy")):
            if topic == "/device" and kind != "stick":
                continue
            ch[topic] = w.register_channel(topic, "json", w.register_schema(name, "jsonschema", b"{}"))
        seq = 0

        def put(topic, t, data):
            nonlocal seq
            seq += 1
            w.add_message(ch[topic], t, data, t, seq)

        for k in range(1200):
            t = 1_700_000_000 * NS + k * NS // 20
            s = k / 20
            hand = kind != "nobody" and 20 <= s < 32
            level = round(127 * (0.55 + 0.4 * ((k * 7 % 31) / 31 - 0.5))) if hand and k % 60 < 50 else 0
            axis = max(0.0, (level / 127 - 0.1) / 0.9)
            if kind == "stick":
                put("/device", t, json.dumps({"axes": [0.0, axis], "buttons": [0]}).encode())
            nav, pad = twist(0.3 + 0.001234567 * (k % 97), 0.1 - 0.00198765 * (k % 41)), twist(0.7 * axis, 0.0)
            put("/nav", t + 1_000_000, nav)
            put("/pad", t + 1_000_000, pad)
            put("/motors", t + 2_000_000, pad if hand else nav)
        w.finish()


def write_arm(path, parts, second=False, joy=False, tail=0):
    """commands of a six-joint arm, 30 a second; a policy works out 16 at a time and each piece starts a little off"""
    import random
    r = random.Random(3)
    with open(path, "wb") as fh:
        w = Writer(fh)
        w.start()
        ch = w.register_channel("/arm/command", "json", w.register_schema("sensor_msgs/msg/JointState", "jsonschema", b"{}"))
        other = w.register_channel("/arm2/command", "json", w.register_schema("sensor_msgs/msg/JointState", "jsonschema", b"{}")) if second else None
        pad = w.register_channel("/pad", "json", w.register_schema("sensor_msgs/msg/Joy", "jsonschema", b"{}")) if joy else None
        note = w.register_channel("/note", "json", w.register_schema("std_msgs/msg/String", "jsonschema", b"{}"))
        p, way = [0.0] * 6, []
        while len(way) < 30 * parts[-1][1]:
            q, k = [x + r.uniform(-0.5, 0.5) for x in p], r.randint(8, 70)
            way += [[a + (b - a) * (10 * u**3 - 15 * u**4 + 6 * u**5) for a, b in zip(p, q)] for u in ((i + 1) / k for i in range(k))]
            p = q
        off = [0.0] * 6
        for n in range(30 * parts[-1][1]):
            hand = next(k for a, b, k in parts if a <= n / 30 < b) == "hand"
            if n % 16 == 0:
                off = [r.gauss(0, 0.01) for _ in range(6)]
            t = 1_700_000_000 * NS + n * NS // 30
            v = [x + r.gauss(0, 0.001) + (0 if hand else o) for x, o in zip(way[n], off)]
            joints = lambda x: json.dumps({"name": [f"j{i}" for i in range(6)], "position": x, "velocity": [], "effort": []}).encode()
            w.add_message(ch, t, joints(v), t, n)
            if second:  # another arm, moved by a hand
                w.add_message(other, t, joints([x + r.gauss(0, 0.001) for x in way[-1 - n]]), t, n)
            if joy:
                w.add_message(pad, t, json.dumps({"axes": [0.0, round(max(0.0, r.uniform(-0.5, 1)), 2) if 300 < n < 600 else 0.0], "buttons": [0]}).encode(), t, n)
        for k in range(tail):
            w.add_message(note, t + k * NS, b"{}", t + k * NS, k)
        w.finish()


def cli(*args):
    code = f"import sys; sys.path.insert(0, {str(ROOT)!r}); from quaill.cli import main; sys.exit(main(sys.argv[1:]))"
    p = subprocess.run([sys.executable, "-c", code, *args], capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr


def say(ok, text):
    global bad
    bad += not ok
    print("ok:" if ok else "FAIL:", text)


with tempfile.TemporaryDirectory() as d:
    for kind, why in (("stick", "stick"), ("no stick", "steps"), ("nobody", None)):
        log = str(pathlib.Path(d) / f"{kind.replace(' ', '')}.mcap")
        write(log, kind)
        code, out = cli("drove", log, "--json")
        rows = json.loads(out)["person_driving"] if code == 0 else [out]
        t0 = 1_700_000_000 * NS
        if why:
            say(code == 0 and rows and {r["evidence"] for r in rows} == {why} and all(19 < (r["start_ns"] - t0) / NS and (r["end_ns"] - t0) / NS < 33 for r in rows), f"{kind}: person found between 20 and 32 s, by {why} {[(round((r['start_ns'] - t0) / NS, 1), round((r['end_ns'] - t0) / NS, 1)) for r in rows] if code == 0 else rows}")
        else:
            say(code == 0 and not rows, f"nobody drove: nothing reported {rows}")
        code, out = cli("drove", log)
        say(kind != "nobody" or "none found (not the same as none)" in out and " 0.0%" not in out and "(0.0%" not in out, f"{kind}: finding nobody is not printed as 0%")
        say(code == 0 and ("PROBABLY DRIVING" in out) == bool(why) and "not proof" in out, f"{kind}: text answer with its limits")
    for kind, said, code_wanted, word in (("stick", "autonomous", 1, "DOESN'T FIT"), ("nobody", "autonomous", 3, "NOTHING IN THE LOG IS AGAINST"), ("nobody", "person", 3, "CAN'T TELL"), ("stick", "person", 3, "CAN'T TELL")):
        code, out = cli("drove", str(pathlib.Path(d) / f"{kind}.mcap"), "--said", said)
        say(code == code_wanted and word in out.split("\n")[1], f"said {said}, log with {kind}: {out.splitlines()[1][:90]}")
    code, out = cli("drove", str(pathlib.Path(d) / "stick.mcap"), str(pathlib.Path(d) / "nobody.mcap"), "--said", "autonomous", "--json")
    say(code == 1 and [x["said"]["answer"] for x in json.loads(out)["logs"]] == ["the log doesn't fit that", "nothing in the log is against that"], "said, two logs, as data")
    arm = str(pathlib.Path(d) / "arm.mcap")
    write_arm(arm, [(0, 40, "policy")])
    code, out = cli("drove", arm, "--said", "autonomous")
    say(code == 3 and "NOTHING IN THE LOG IS AGAINST" in out and "put it into a file" in out and cli("drove", arm, "--said", "person")[0] == 1, f"an arm moved in planned pieces speaks against a person, and is never a flat yes for software: {out.splitlines()[1][:120]}")
    for kw, word, what in (({"second": True}, "No such mark is on /arm2/command", "one arm's beat doesn't speak for the other arm"), ({"joy": True}, "The joystick-type messages on /pad changed", "nor for a joystick that was moved"), ({"tail": 9}, "nothing shows who moved the robot then", "nor for the time after the arm stopped")):
        write_arm(arm, [(0, 40, "policy")], **kw)
        code, out = cli("drove", arm, "--said", "autonomous")
        say(code == 3 and "CAN'T TELL" in out.split("\n")[1] and word in out, f"{what}: {out.splitlines()[1][:200]}")
    write_arm(arm, [(0, 40, "policy"), (40, 65, "hand"), (65, 105, "policy")])
    code, out = cli("drove", arm, "--said", "autonomous")
    say(code == 3 and "its beat is missing from" in out, f"a hand takes over in the middle: {out.splitlines()[1][:150]}")
    write_arm(arm, [(0, 60, "hand")])
    say(cli("drove", arm, "--said", "autonomous")[0] == 3 and cli("drove", arm, "--said", "person")[0] == 3, "a hand on a device nobody recorded: can't tell")
    code, out = cli("verify", log)
    say(code == 0 and "ORDINARY_LOG" in out and "quaill drove" in out, f"verify gives an ordinary log the built-in checks only, and points to drove {code}")
    say(cli("verify", log, "--profile", "quaill-control")[0] == 1, "asked for Quaill Records' own channels, it fails a log without them")
    many = [str(pathlib.Path(d) / f"{k}.mcap") for k in ("stick", "nostick", "nobody")]
    n = json.loads(cli("drove", many[0], "--json")[1])["numbers"]
    say(57 < n["driving_ns"] / NS < 61 and 8 < n["person_ns"] / NS < 13 and n["takeovers"] == 1 and 26 < n["longest_without_person_ns"] / NS < 29, f"numbers: {({k: round(v / NS, 1) if k.endswith('ns') else v for k, v in n.items()})}")
    t = json.loads(cli("drove", *many, "--json")[1])["total"]
    say(t["logs_counted"] == 3 and t["takeovers"] == 2 and 170 < t["driving_ns"] / NS < 182, "numbers over three logs")
    say(cli("drove", *many, str(pathlib.Path(d) / "typo.mcap"))[0] == 2, "a name that doesn't exist stops the run")
    (pathlib.Path(d) / "broken.mcap").write_bytes(b"not a log")
    code, out = cli("drove", *many, str(pathlib.Path(d) / "broken.mcap"))
    say(code == 2 and "3 of 4 counted" in out and "Not counted" in out, "a log that can't be counted is said, not hidden")
    code, out = cli("drove", str(pathlib.Path(d) / "missing.mcap"))
    say(code == 2, "a file that is not there: exit 2")
print("ok: drove" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
