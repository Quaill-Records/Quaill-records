"""python tests/check_setup.py   The setup file: what somebody says about a robot is used, named in the report, and never turned into evidence."""
import contextlib
import io
import json
import math
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from mcap.writer import Writer  # noqa: E402

from quaill.cli import main  # noqa: E402
from quaill.setup import load_setup  # noqa: E402

bad = 0


def say(ok, name, saw=""):
    global bad
    bad += not ok
    print("ok   " if ok else "FAIL ", name, "" if ok else str(saw)[:600])


def quaill(*args):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            code = main([str(a) for a in args])
        except SystemExit as e:
            code = e.code
    return code, out.getvalue(), err.getvalue()


def log(path, *, ignored, ramp=False):
    """90 s: a program on /nav, a joystick that makes the commands on /teleop, and /cmd_vel repeating one of the two"""
    with open(path, "wb") as f:
        w = Writer(f)
        w.start()
        twist = w.register_channel("/nav/cmd_vel", "json", w.register_schema("geometry_msgs/msg/Twist", "jsonschema", b"{}"))
        s2 = w.register_schema("geometry_msgs/msg/Twist", "jsonschema", b"{}")
        tele, out = (w.register_channel(t, "json", s2) for t in ("/teleop/cmd_vel", "/cmd_vel"))
        wheels = w.register_channel("/wheels", "json", w.register_schema("acme_msgs/msg/WheelSpeeds", "jsonschema", b"{}"))
        joy = w.register_channel("/joy", "json", w.register_schema("sensor_msgs/msg/Joy", "jsonschema", b"{}"))

        def put(c, t, d):
            w.add_message(c, t, json.dumps(d).encode(), t)

        def cmd(x, z):
            return {"linear": {"x": x, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": z}}

        now = [0.0, 0.0]
        for k in range(1800):
            t = 17 * 10**17 + k * 50_000_000
            a, b = round(127 * math.sin(k / 37) * math.sin(k / 11)) / 127, round(127 * math.sin(k / 53 + 1)) / 127
            person, soft = cmd(0.8 * a, 1.1 * b), cmd(0.31 + 0.05 * math.sin(k / 90.7), 0.2 * math.sin(k / 61.3))
            if ramp:  # an acceleration limit so slow that the commands hardly look like the stick
                now = [now[0] + max(-0.01, min(0.01, 0.8 * a - now[0])), now[1] + max(-0.01, min(0.01, 1.1 * b - now[1]))]
                person = cmd(*now)
            put(wheels, t, {"left": 0.1, "right": k / 1800})
            put(joy, t, {"axes": [a, b, 0.0, 0.0], "buttons": [1, 0, 0, 0]})
            put(tele, t + 4_000_000, person)
            put(twist, t + 5_000_000, soft)
            put(out, t + 9_000_000, soft if ignored else person)
        w.finish()


with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d:
    d = Path(d)

    def setup(name, **k):
        (d / name).write_text(json.dumps(k), encoding="utf-8")
        return d / name

    log(d / "ignored.mcap", ignored=True)
    log(d / "driven.mcap", ignored=False)

    # ---- the file itself ----
    for name, k in {"a typo in a key": {"motor": ["/cmd_vel"]}, "a list that is none": {"motors": 3}, "a topic that is a person's and a program's": {"person": ["/a"], "software": ["a"]}, "a rate in words": {"batch": {"rate": "30"}},
                    "a rate of nothing": {"batch": {"rate": 0}}, "yes in words": {"batch": {"sent_commands": "no"}}}.items():
        code, out, err = quaill("drove", d / "driven.mcap", "--setup", setup("x.json", **k))
        say(code == 2 and "setup file" in err and not out, f"{name} stops before any log is read", (code, out, err))
    (d / "twice.json").write_text('{"motors": ["/cmd_vel"], "motors": []}')
    code, out, err = quaill("drove", d / "driven.mcap", "--setup", d / "twice.json")
    say(code == 2 and "twice" in err and not out, "a key that stands twice stops: only one would count", (code, out, err))
    for v in (False, 0, {}):
        say(quaill("drove", d / "driven.mcap", "--setup", setup("f.json", motors=v))[0] == 2, f"motors: {v} is no list, and not an empty answer either")
    say(quaill("drove", d / "driven.mcap", "--setup", setup("f.json", motors=None, person=""))[0] == 0, "a question left empty is fine")
    for k, t in (("motors", "/joy"), ("motors", "/wheels"), ("person", "/wheels")):
        code, out, _ = quaill("drove", d / "driven.mcap", "--setup", setup("w.json", **{k: [t]}))
        say(code == 0 and "that answer changed nothing" in out, f"{t} under {k} can't be used, and the report says so", out)
    say("changed nothing" not in quaill("drove", d / "driven.mcap", "--setup", setup("w.json", person=["/joy"], motors=["/cmd_vel"], software=["/wheels"]))[1], "answers that are used aren't called unused")
    say(quaill("drove", d / "driven.mcap", "--setup", d / "none.json")[0] == 2, "a setup file that isn't there stops")
    s = load_setup(str(setup("n.json", robot="cart", motors="cmd_vel", _note="mine", batch={"rate": 30, "sent_commands": True})))
    say(s.motors == ["/cmd_vel"] and s.batch == {"rate": 30, "sent_commands": True}, "one name may stand alone, without its slash, and notes are allowed", s)

    # ---- the questions ----
    code, out, _ = quaill("setup", d / "driven.mcap")
    q = json.loads(out)
    say(code == 0 and set(q["_topics_in_this_log"]) == {"/joy", "/cmd_vel", "/nav/cmd_vel", "/teleop/cmd_vel"} and not any(q[k] for k in ("motors", "person", "software", "own_commands")), "the questions name the log's topics and answer nothing", out)
    code = quaill("setup", d / "driven.mcap", "--out", d / "robot.json")[0]
    (d / "robot.json").write_text("mine")
    say(code == 0 and quaill("setup", d / "driven.mcap", "--out", d / "robot.json")[0] == 2 and (d / "robot.json").read_text() == "mine", "answers that somebody filled in aren't overwritten")

    # ---- what it changes ----
    m = setup("m.json", motors=["/cmd_vel"])
    out = quaill("drove", d / "driven.mcap", "--setup", m)[1]
    say("A PERSON WAS PROBABLY DRIVING" in out and "somebody's word" in out and load_setup(str(m)).sha256 in out, "a joystick that the motors followed still counts, and the report names the file", out)
    say("--setup" in out.rstrip().split("\n")[-1], "the closing line repeats the command with it", out[-300:])
    out = quaill("drove", d / "ignored.mcap", "--setup", m)[1]
    say("A PERSON WAS PROBABLY DRIVING" not in out, "a joystick that the motors didn't follow isn't called driving", out)
    out = quaill("drove", d / "driven.mcap", "--setup", setup("lie.json", software=["/cmd_vel", "/teleop/cmd_vel"]))[1]
    say("A PERSON WAS PROBABLY DRIVING" in out, "a false word that only software writes the commands doesn't hide the joystick that made them", out)
    code, out, _ = quaill("drove", d / "ignored.mcap", "--setup", setup("p.json", person=["/cmd_vel"]), "--said", "person")
    say(code != 0 and "THE LOG FITS THAT" not in out, "the setup file alone is never a yes to its own claim", (code, out))
    code, out, _ = quaill("drove", d / "driven.mcap", "--setup", setup("sj.json", software=["/joy", "/cmd_vel", "/teleop/cmd_vel"]), "--said", "autonomous")
    say("IF THE SETUP FILE IS RIGHT" in out and "Without it the answer is: the log doesn't fit that" in out, "a joystick that the setup file calls software is left out, and the report says so", out)
    code, out, _ = quaill("drove", d / "driven.mcap", "--setup", setup("oj.json", own_commands=["/joy"]))
    say("A PERSON WAS PROBABLY DRIVING" in out and "couldn't be read as commands" in out, "a joystick named as a command topic is still a joystick", out)
    code, out, _ = quaill("drove", d / "ignored.mcap", "--setup", setup("mt.json", motors=["/teleop/cmd_vel"]), "--said", "person")
    say(code == 3 and "only if the setup file is right" in out, "naming the wrong motors topic is never a yes", (code, out))
    say(quaill("verify", d / "driven.mcap", "--setup", setup("q.json", own_commands=["/quaill/control_mode"]))[0] == 2, "the recorder's own topics can't be named")
    log(d / "ramp.mcap", ignored=False, ramp=True)
    code, out, _ = quaill("drove", d / "ramp.mcap", "--said", "autonomous")
    say(code != 0 and "NO SIGN OF A PERSON" not in out and "NOTHING IN THE LOG IS AGAINST" not in out, "a stick that was moved while nothing could be matched to it is not passed over", out)
    say(quaill("verify", d / "driven.mcap", "--setup", setup("odd.json", person=["/quaill_x"]))[0] == quaill("verify", d / "driven.mcap")[0], "a person's topic without commands accuses nobody")
    code, out, _ = quaill("drove", d / "driven.mcap", "--setup", setup("gone.json", motors=["/base/cmd"]))
    say("no such topic" in out, "a topic that isn't in the log is named", out)
    code, out, _ = quaill("drove", d / "driven.mcap", "--setup", m, "--json")
    say(json.loads(out)["setup"]["motors"] == ["/cmd_vel"], "it is in the JSON too", out[:300])
    code, out, _ = quaill("verify", d / "driven.mcap", "--setup", m)
    say("setup    Setup file" in out, "verify names it too", out[:600])
    say("setup" not in quaill("drove", d / "driven.mcap", "--json")[1], "without one, nothing is said about it")
print("\nsetup ok" if not bad else f"\n{bad} FAILED")
raise SystemExit(bool(bad))
