"""Somebody's account of who drove, held against an ordinary log (quaill/claims.py): a log with no Quaill Records channels at all.
Run: python tests/check_claims.py [path to an events.jsonl, only to see that it is read]
"""
import json
import pathlib
import sys
import tempfile
from datetime import datetime, timedelta, timezone

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from quaill import gen as G
from quaill.engine import run

plain = G.delivery_records
bad = 0


def ordinary(path, defect, name="/assist/cmd_vel", most=False, planner=False):
    """the demo drive, a human at 01:00-01:30 (and hidden at 06:00-06:20), with every Quaill Records channel left out"""
    if name != "/teleop/cmd_vel":
        G.GEN_MSG_DEFS[name] = G.GEN_MSG_DEFS["/cmd_vel"]
    R = [G.Rec(r.t, r.order, name if r.topic == "/teleop/cmd_vel" else r.topic, r.payload) for r in plain(defect, 600.0, 1, G.DEFAULT_START) if not r.topic.startswith("/quaill/")]
    if most:  # the motors also follow the same input from 02:00 to 09:00, which is most of the time called autonomous
        G.GEN_MSG_DEFS["/planner"] = G.GEN_MSG_DEFS["/cmd_vel"]
        extra = [r for r in R if r.topic == "/cmd_vel" and 120 <= (r.t - G.DEFAULT_START) / 1e9 < 540]
        R += [G.Rec(r.t, 1, name, r.payload) for r in extra] + ([G.Rec(r.t, 0, "/planner", r.payload) for r in extra] if planner else [])
        R.sort(key=lambda r: (r.t, r.order))
    enc = G.Encoder("cdr")
    G.write_mcap(str(path), [G.Entry(r.t, r.order, r.topic, r.payload, enc.encode(r.topic, r.payload, r.t), None) for r in R], enc)
    return str(path)


def expect(name, log, account, grade, code, suffix=".json"):
    global bad
    p = d / ("account" + suffix)
    p.write_text(account if isinstance(account, str) else json.dumps(account), encoding="utf-8")
    r = run(log, "none", "", 2.0, "", claims_path=str(p))
    codes = [f.code for f in r.findings if f.level == "L2"]
    g = r.grades()["L2 control"]
    ok = g == grade and (code in codes if code else not {"CONTROL_INCONSISTENT", "CONTROL_SUSPECT", "CLAIMS_UNREADABLE"} & set(codes))
    bad += not ok
    print("ok:" if ok else "FAIL:", name, "->", g, codes)


def J(*spans):
    return {"claims": [{"from": a, "to": b, "who": w} for a, b, w in spans]}


def event_log(changes):
    t0 = datetime.fromtimestamp(G.DEFAULT_START / 1e9, timezone.utc)
    base = {"robot_id": "r1", "session_id": "s1", "task_id": None}
    at = lambda s: (t0 + timedelta(seconds=s)).strftime("%Y-%m-%dT%H:%M:%S.%f") + "Z"
    ev = [{**base, "seq": 0, "ts": at(0), "type": "session_start", "scopes": ["whole_robot"], "initial_states": {"whole_robot": "ai"}}]
    ev += [{**base, "seq": i + 1, "ts": at(s), "type": "transition", "scope": "whole_robot", "state": st, "actor_id": "op-7" if "human" in st else None} for i, (s, st) in enumerate(changes)]
    ev.append({**base, "seq": len(ev), "ts": at(599), "type": "session_end"})
    return "\n".join(json.dumps(e) for e in ev)


with tempfile.TemporaryDirectory() as td:
    d = pathlib.Path(td)
    honest, hidden = ordinary(d / "honest.mcap", None), ordinary(d / "hidden.mcap", "hidden-teleop")
    named = ordinary(d / "named.mcap", None, "/teleop/cmd_vel")
    TRUE = J(("0:00", "1:00", "autonomous"), ("1:00", "1:30", "human"), ("1:30", "10:00", "autonomous"))
    expect("a true account", honest, TRUE, "PARTIAL", None)
    expect("a true account, times a few seconds off", honest, J(("0:00", "0:57", "autonomous"), ("0:57", "1:27", "human"), ("1:27", "10:00", "autonomous")), "PARTIAL", None)
    expect("an account that leaves out the second human stretch", hidden, TRUE, "FAIL", "CONTROL_INCONSISTENT")
    expect("an account that hides most of the drive", ordinary(d / "most.mcap", None, most=True), TRUE, "PARTIAL", "CONTROL_SUSPECT")
    expect("a true account, the robot's own planner sends through the same topic", ordinary(d / "planner.mcap", None, most=True, planner=True), TRUE, "PARTIAL", None)
    expect("the same as CSV", hidden, "from,to,who\n0,60,autonomous\n60,90,human\n90,600,autonomous\n", "FAIL", "CONTROL_INCONSISTENT", ".csv")
    expect("the same as a JSONL event log", hidden, event_log([(60, "human_remote"), (90, "ai")]), "FAIL", "CONTROL_INCONSISTENT", ".jsonl")
    expect("a true JSONL event log", hidden, event_log([(60, "human_remote"), (90, "ai"), (360, "human_remote"), (380, "ai")]), "PARTIAL", None, ".jsonl")
    expect("'autonomous all day', human topic has a usual name", named, J(("0:00", "10:00", "autonomous")), "FAIL", "CONTROL_INCONSISTENT")
    expect("GAP 'autonomous all day', human topic has an unusual name: cannot be told, but it is named", honest, J(("0:00", "10:00", "autonomous")), "PARTIAL", "COMMAND_SOURCES")
    for name, text in (("overlapping claims", J(("0:00", "2:00", "human"), ("1:00", "3:00", "autonomous"))), ("a word nobody defined", J(("0:00", "1:00", "robot-ish"))), ("times outside the log", J(("50:00", "51:00", "human"))), ("backwards", J(("2:00", "1:00", "human"))), ("not an account", "hello"), ("empty", "")):
        expect(name, honest, text, "NOT ASSESSABLE", "CLAIMS_UNREADABLE")
    r = run(hidden, "none", "", 2.0, "")
    f = [f.message for f in r.findings if f.code == "COMMAND_SOURCES"]
    bad += not f
    print("ok:" if f else "FAIL:", "no account given ->", f and f[0][:120])
if len(sys.argv) > 1:
    from quaill.claims import load_claims

    c = load_claims(sys.argv[1], 0, 2**62)
    print("ok: read", c.kind, "with", len(c.spans), "stretches:", [(round((b - a) / 1e9), w) for a, b, w, _ in c.spans][:12])
print("ok: claims" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
