"""What a newcomer types: a wrong name, a typo in a file, an option that doesn't fit. No file of theirs may be lost, no typo may end in a
pass or in an accusation, and the message has to say what to do. Run: python tests/check_usage.py"""
import contextlib
import io
import json
import os
import shlex
import sys
import tempfile
from pathlib import Path

HERE = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent)
sys.path.insert(0, str(HERE))
from quaill.cli import main  # noqa: E402

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({str(saw)[:500]})"))


def quaill(*args):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            code = main([str(a) for a in args])
        except SystemExit as e:
            code = e.code
    return code, out.getvalue(), err.getvalue()


with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
    d = Path(tmp) / "Мой робот 日本 & (1)"
    d.mkdir()
    log, bag = d / "a clean log.mcap", d / "a bag.bag"
    r = quaill("gen", log)
    check("gen writes a log into a folder with spaces and other alphabets", r[0] == 0 and log.is_file(), r)
    quaill("gen", bag, "--scenario", "ros1-plain")
    vehicle = d / "vehicle.mcap"
    quaill("gen", vehicle, "--scenario", "remote-vehicle")

    # nothing of theirs is lost
    mine = d / "my recordings"
    (mine / "deep").mkdir(parents=True)
    (mine / "deep" / "notes.txt").write_text("mine")
    for box in ("rosbag2-mcap", "rosbag2-mcap-split", "rosbag2-sqlite"):
        r = quaill("gen", mine, "--container", box, "--encoding", "cdr")
        check(f"gen ... --container {box} leaves a folder alone that is already there", r[0] == 2 and "already there" in r[2] and (mine / "deep" / "notes.txt").is_file(), r)
        (mine / "deep").mkdir(parents=True, exist_ok=True)
        (mine / "deep" / "notes.txt").write_text("mine")
    before = log.read_bytes()
    r = quaill("gen", log, "--seed", "2")
    check("gen doesn't overwrite a log", r[0] == 2 and log.read_bytes() == before, r)
    r = quaill("gen", d / "bag", "--container", "rosbag2-sqlite", "--encoding", "cdr", "--defect", "truncate")
    check("a free name still works, folder and defect included", r[0] == 0 and (d / "bag" / "metadata.yaml").is_file(), r)
    before = bag.read_bytes()
    r = quaill("verify", bag, "--out", bag)
    check("verify --out doesn't write the report over the log", r[0] == 2 and bag.read_bytes() == before, r)
    r = quaill("verify", bag, "--out", d / "report.json"), quaill("verify", bag, "--out", d / "report.json")
    check("a report may be written again", [x[0] for x in r] == [0, 0] and json.loads((d / "report.json").read_text())["exit_code"] == 0, r)

    # options that did nothing
    for args in (("--defect", "edit", "--duration", "60"), ("--scenario", "ros1-plain", "--defect", "edit"), ("--scenario", "ros1-plain", "--container", "rosbag2-mcap"), ("--duration", "-5")):
        r = quaill("gen", d / "x.mcap", *args)
        check(f"gen {' '.join(args)}: said, not left out silently", r[0] == 2 and not (d / "x.mcap").exists(), r)
    for x in ("0", "-1", "nan", "abc"):
        r = quaill("verify", log, "--gap-seconds", x)
        check(f"--gap-seconds {x} is a usage error, no gap in the log", r[0] == 2 and "number of seconds" in r[2], r)
    check("--gap-seconds 0.5 is fine", quaill("verify", log, "--gap-seconds", "0.5")[0] in (0, 1))

    # rule sets
    f = d / "p.json"
    for text in ("{}", '{"itmes": []}', '{"name": "x", "items": []}', "{bad"):
        f.write_text(text)
        r = quaill("verify", log, "--profile", f)
        check(f"a rule set that asks nothing is no pass: {text}", r[0] == 2 and "p.json" in r[2], r)
    f.write_text('{"items": [{"id": "S", "topic": "/odom"}]}')
    r = quaill("verify", log, "--profile", f)
    check("a small rule set of one's own works", r[0] == 0 and "1/1 items" in r[1], r)
    for text in ("{}", '{"item": {"A9": {"topic": "/x"}}}', '{"items": {"A9": {"topics": "/x"}}}', '{"events": {"topc": "/x"}}', "{bad"):
        f.write_text(text)
        r = quaill("verify", vehicle, "--profile", "stvfernlv-anlage3", "--map", f)
        check(f"a map with a typo isn't left out silently: {text}", r[0] == 2 and "map" in r[2], r)
    f.write_text('{"_note": "ours", "profile": "stvfernlv-anlage3", "items": {"A13": {"required": false, "_why": "no radio"}}}')
    r = quaill("verify", vehicle, "--profile", "stvfernlv-anlage3", "--map", f)
    check("a good map with notes in it works", r[0] == 0, r)

    # a file beside the log that can't be used
    f.write_text("from,to,who\n0:00,0:30,robot\n")
    r = quaill("verify", bag, "--claims", f)
    check("a typo in the account is no fault of the log's format, and no pass", r[0] == 1 and "L0 format        PASS" in r[1] and "CLAIMS_UNREADABLE" in r[1], r)
    r = quaill("stamp", log)
    check("stamp on the log itself says what it wants", r[0] == 2 and "witness file" in r[2] and "codec" not in r[2], r)

    # messages
    r = quaill("who", log, "--at", "5m30s")
    check("a time that can't be read: the message shows how to write one", r[0] == 2 and "5:30" in r[2] and "isoformat" not in r[2], r)
    check("times that can", [quaill("who", log, "--at", x)[0] for x in ("5:30", "330", "0:05:30", "2026-10-23T18:05:30Z", "2026-10-23 18:05")] == [0] * 5)
    r = quaill("who", bag, "--at", "0:10")
    check("who on an ordinary log points to drove", r[0] == 3 and "quaill drove" in r[1], r)
    r = quaill("drove", bag, "--commands", "nope")
    check("a wrong --commands topic isn't the log's fault, and the topics are named", r[0] == 2 and "log itself can be read" in r[1] and "/cmd_vel" in r[1], r)
    r = quaill("setup", bag, "--out", d / "robot.json")
    line = r[1].split("then: ", 1)[-1].strip()
    words = shlex.split(line) if os.name != "nt" else line.split('"')[1::2]
    check("the command that setup prints can be pasted, spaces and all", {str(bag), str(d / "robot.json")} <= set(words), r)
    r = quaill("setup", bag)
    check("setup on a log with commands lists them", "/cmd_vel" in json.loads(r[1])["_topics_in_this_log"] and "_no_commands_found" not in json.loads(r[1]), r)
    from mcap.writer import Writer

    with open(d / "scan.mcap", "wb") as f:
        w = Writer(f)
        w.start()
        c = w.register_channel("/scan", "json", w.register_schema("sensor_msgs/msg/LaserScan", "jsonschema", b"{}"))
        for k in range(20):
            w.add_message(c, 10**18 + k * 10**8, b'{"n": 1}', 10**18 + k * 10**8)
        w.finish()
    r = quaill("setup", d / "scan.mcap")
    check("on a log without any it says so and names the topics", "/scan" in json.loads(r[1]).get("_no_commands_found", ""), r)
print("\nusage ok" if not bad else f"\n{bad} FAILED")
raise SystemExit(1 if bad else 0)
