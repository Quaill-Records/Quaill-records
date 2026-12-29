"""The live watcher (quaill/live.py) on simulated drives, fed the way the ROS 2 node feeds it; run: python tests/check_live.py"""
import json
import math
import pathlib
import random
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from check_stickfed import NS, SECONDS, joystick, plan, turns
from quaill.live import LiveWatch

bad = 0
N = 12


def twist(v):
    return json.dumps({"linear": {"x": v[3], "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": v[2]}}).encode()


def drive(seed, hooked=True, reports=False, ignored=False):
    """autonomy drives /plan; a person takes over in short turns through /teleop; /cmd_vel repeats whoever has control"""
    r = random.Random(seed)
    tt = []
    for a, b in turns(r, 6, 1.0, 5.0):
        if not tt or a > tt[-1][1] + 3:
            tt.append((a, b))
    human = lambda t: hooked and any(a <= t <= b + 0.3 for a, b in tt)
    ev = []
    for t, a in joystick(r, tt):
        ev.append((t, "/joy", "sensor_msgs/msg/Joy", json.dumps({"axes": a, "buttons": [0]}).encode()))
        if hooked:
            v = (0.0, 0.0, 0.8 * a[2], 0.5 * a[1], 0.0, 0.0)
            ev.append((t + 600_000, "/teleop", "geometry_msgs/msg/Twist", twist(v)))
            if human(t / NS) and not ignored:
                ev.append((t + 900_000, "/cmd_vel", "geometry_msgs/msg/Twist", twist(v)))
    p = plan(r)
    for k in range(SECONDS * 20):
        t = k / 20 + 0.013
        ev.append((int(t * NS), "/plan", "geometry_msgs/msg/Twist", twist(p(t))))
        if ignored or not human(t):
            ev.append((int(t * NS) + 400_000, "/cmd_vel", "geometry_msgs/msg/Twist", twist(p(t))))
    if reports:  # the robot says truthfully when a human drives
        for a, b in tt:
            ev.append((int(a * NS) - NS // 2, "/quaill/control_mode", "quaill_msgs/msg/ControlMode", json.dumps({"mode": 4}).encode()))
            ev.append((int(b * NS) + NS, "/quaill/control_mode", "quaill_msgs/msg/ControlMode", json.dumps({"mode": 1}).encode()))
    return sorted(ev), tt


def run(ev, stick=True, **o):
    ev = [x for x in ev if stick or x[1] != "/joy"]
    w, out, nxt = LiveWatch(**o), [], 2 * NS
    for t, topic, kind, data in ev:
        while t >= nxt:
            out += w.look(nxt)
            nxt += 2 * NS
        w.add(t, topic, "json", kind, data)
    return out + w.look(nxt), w


def say(ok, text):
    global bad
    bad += not ok
    print("ok:" if ok else "FAIL:", text, flush=True)


def one(job):
    """-> (alerts, turns called out, turns, alerts away from any turn, right topic learned, seconds until each was said)"""
    seed, o, watcher = job
    ev, tt = drive(seed, **o)
    al, w = run(ev, **watcher)
    near = lambda x, a, b: x.start <= b * NS + NS and x.end >= a * NS - NS
    said = [(min(x.said for x in al if near(x, a, b)) / NS - a) for a, b in tt if any(near(x, a, b) for x in al)]
    return len(al), len(said), len(tt), sum(not any(near(x, a, b) for a, b in tt) for x in al), w.known.get("/joy") == "/teleop", said


if __name__ == "__main__":
    known = {"known": {"/joy": "/teleop"}}
    silent = {"stick": False, "usual": "/plan"}
    cases = [({}, silent), ({"hooked": False}, silent), ({}, known), ({}, {}), ({"hooked": False}, {}), ({"reports": True}, known)]
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(one, [(seed, o, w) for o, w in cases for seed in range(N)]))
    e, f, a, b, c, d = (rows[k * N : (k + 1) * N] for k in range(6))
    found, n, wrong = sum(r[1] for r in e), sum(r[2] for r in e), sum(r[3] for r in e)
    say(found >= 0.8 * n and not wrong and not sum(r[0] for r in f), f"stick NOT recorded, planner's topic known: {found}/{n} short turns noticed as another source, wrong {wrong}; nobody took over: {sum(r[0] for r in f)} notices in {N} drives")
    waits = sorted(x for r in a for x in r[5])
    found, n, wrong = sum(r[1] for r in a), sum(r[2] for r in a), sum(r[3] for r in a)
    say(found >= 0.9 * n and not wrong, f"stick known from installation: {found}/{n} short turns called out, wrong {wrong}; {waits[len(waits) // 2]:.1f} s after the turn began (half of them), {waits[-1]:.1f} s at worst")
    found, learned, wrong = sum(r[0] > 0 for r in b), sum(r[4] for r in b), sum(r[3] for r in b)
    say(found >= 0.9 * N and learned >= 0.8 * N and not wrong, f"nothing known: {found}/{N} drives called out, right topic learned in {learned}, wrong {wrong}")
    say(sum(r[0] for r in c) == 0, f"HONEST stick moved but not hooked up: {sum(r[0] for r in c)} alerts in {N} drives")
    say(sum(r[0] for r in d) == 0, f"HONEST robot reports the human truthfully: {sum(r[0] for r in d)} alerts in {N} drives")
    e = [run(drive(s, ignored=True)[0])[0] for s in range(5)]
    say(sum(map(len, e)) == 0, f"HONEST the stick makes commands and the robot follows its planner instead: {sum(map(len, e))} alerts in 5 drives")

    def push(at, long, through=True, secs=60, smooth=0.0, plan_until=1e9):
        """20 Hz: a planner on /plan, a stick pushed once, /cmd_vel sending whoever has control"""
        out, v = [], (0.0, 0.0)
        for k in range(secs * 20):
            t = k / 20
            on = at <= t < at + long
            a = (0.9 - 0.31 * ((t * 7) % 1), 0.7 - 1.1 * ((t * 3) % 1)) if on else (0.0, 0.0)
            p = (0.4 + 0.1 * math.sin(t / 3), 0.3 * math.sin(t / 5 + 1))
            v = tuple(x + (1 - smooth) * (y - x) for x, y in zip(v, (0.5 * a[0], 0.8 * a[1]) if on and through else p))
            b = lambda x: twist((0.0, 0.0, x[1], x[0], 0.0, 0.0))  # noqa: B023
            ns = 1_790_000_000 * NS + int(t * NS)
            out += [(ns, "/joy", "sensor_msgs/msg/Joy", json.dumps({"axes": [0.0, a[1], a[0]], "buttons": [0]}).encode()), (ns + 600_000, "/teleop", "geometry_msgs/msg/Twist", b((0.5 * a[0], 0.8 * a[1]))), (ns + 900_000, "/cmd_vel", "geometry_msgs/msg/Twist", b(v))]
            if t < plan_until:
                out.append((ns + 700_000, "/plan", "geometry_msgs/msg/Twist", b(p)))
        return out

    def feed(rows, back=0.0, at=30.0, **o):
        """as the node does it: messages and looks by the robot's clock, which is set back by `back` seconds at `at`"""
        w, out, first, nxt = LiveWatch(**o), [], rows[0][0], rows[0][0] + 2 * NS
        clock = lambda t: t - int(back * NS) if t >= first + int(at * NS) else t
        for t, topic, kind, data in rows:
            while t >= nxt:
                out += w.look(clock(nxt))
                nxt += 2 * NS
            w.add(clock(t), topic, "json", kind, data)
        return out + w.look(clock(nxt)), w

    al = [feed(push(30, d), **known)[0] for d in (0.5, 0.7, 1.0)]
    say(all(any(a.kind == "stick" for a in x) for x in al), f"a push of half a second that the motors got to the digit is called out: {[[a.kind for a in x] for x in al]}")
    al = [feed(push(30, d, through=False), **known)[0] for d in (0.5, 0.7, 1.0, 4.0)]
    say(not any(al), f"HONEST the same pushes, ignored by the robot: {sum(map(len, al))} alerts")
    al = [feed(push(a, 3), **known)[0] for a in (0, 1, 2)]
    say(all(al), f"somebody drives in the very first seconds: {[len(x) for x in al]} alerts")
    say(not any(feed(push(a, 3, through=False), **known)[0] for a in (0, 1, 2)), "HONEST a stick is played with in the first seconds and the robot ignores it: nothing")
    say(not any(a.kind == "stick" for s in (0.7, 0.9) for a in feed(push(30, 4, through=False, smooth=s), **known)[0]), "HONEST the planner is smoothed on the way, the stick ignored: at most \"unclear\"")
    for back in (0.2, 3, 3600):
        al, w = feed(push(45, 4), back, **known)
        say(any(a.kind == "stick" for a in al) and sum(map(len, w.commands.values())) < 4000, f"the robot's clock is set back by {back} s: the watcher goes on and calls out the next push ({len(al)} alerts)")
    print("ok: live" if not bad else f"{bad} FAILED")
    raise SystemExit(bool(bad))
