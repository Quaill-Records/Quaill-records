"""Did the robot move the way its recorded commands say it should?

Wheel odometry is a second witness inside an ordinary log: no Quaill channel is needed. If the robot moves in a way
none of the recorded commands of the last second explains, then either commands are missing from the log, or
something else moved the robot (a person, a slope, a second driver whose commands were not recorded). The check
says "not explained" and stops there: movement alone never proves who drove.

Messages can reach the recorder seconds late over a wireless link, so measurements are placed by the time they were taken
(header stamp), not the time they were received. This is a warning, never a failure.
"""
from __future__ import annotations

import bisect
import json
import struct
from dataclasses import dataclass, field

from ..findings import NS, Finding, fmt_rel
from ..mcapio import LogFile
from .trace import command_vector, may_be_command

WINDOW_NS = NS  # a movement may answer any command of the last second (motors ramp, links delay)
SLACK_NS = NS // 20
SPEED_TOL, TURN_TOL = 0.05, 0.15  # m/s, rad/s
MIN_RUN_NS = NS // 2
JOIN_NS = NS // 2
MIN_MOVING = 60  # measurements with movement needed before anything is said
MIN_EXPLAINED = 0.7  # below this the two topics simply do not describe the same thing (units, frames, another robot)


def measured_motion(encoding: str, schema_name: str | None, data: bytes) -> tuple[int, float, float, float] | None:
    """(time taken, forward, sideways, turn) from a nav_msgs/Odometry message. Read while streaming, so the bytes need not be kept."""
    if not schema_name or schema_name.rsplit("/", 1)[-1] != "Odometry" or len(data) > 4096:
        return None
    try:
        if encoding == "json":
            o = json.loads(data)
            s, tw = o["header"]["stamp"], o["twist"]["twist"]
            t = int(s.get("sec", 0)) * NS + int(s.get("nanosec", s.get("nsec", 0)))
            out = (t, float(tw["linear"]["x"]), float(tw["linear"].get("y", 0.0)), float(tw["angular"]["z"]))
        elif encoding == "cdr":
            e = "<" if data[1] & 1 else ">"
            b = memoryview(data)[4:]
            sec, nsec, n = struct.unpack_from(e + "iII", b, 0)
            p = 12 + n
            p += -p % 4
            (n,) = struct.unpack_from(e + "I", b, p)
            p += 4 + n
            p += -p % 8
            v = struct.unpack_from(e + "6d", b, p + 8 * (7 + 36))
            out = (sec * NS + nsec, v[0], v[1], v[5])
        elif encoding == "ros1":  # a sequence number first, and no padding
            _, sec, nsec, n = struct.unpack_from("<4I", data, 0)
            p = 16 + n
            (n,) = struct.unpack_from("<I", data, p)
            v = struct.unpack_from("<6d", data, p + 4 + n + 8 * (7 + 36))
            out = (sec * NS + nsec, v[0], v[1], v[5])
        else:
            return None
    except Exception:
        return None
    return out if all(x == x and abs(x) < 1e6 for x in out[1:]) else None


@dataclass
class MotionResult:
    command_topic: str | None = None
    motion_topic: str | None = None
    explained: float | None = None  # share of the moving measurements that a recorded command explains
    findings: list[Finding] = field(default_factory=list)


def _moving(m) -> bool:
    return abs(m[1]) > SPEED_TOL or abs(m[2]) > SPEED_TOL or abs(m[3]) > TURN_TOL


def _unexplained(cmds, times, meas):
    """measurements that no command of the last second accounts for; ramps between two commands count as explained"""
    out = []
    tol = (SPEED_TOL, SPEED_TOL, TURN_TOL)
    for m in meas:
        if m[0] < times[0] + SLACK_NS or m[0] > times[-1] + WINDOW_NS:
            continue  # the log holds no commands yet, or none any more
        i, j = bisect.bisect_left(times, m[0] - WINDOW_NS), bisect.bisect_right(times, m[0] + SLACK_NS)
        part = cmds[i:j]
        for k in range(3):
            vals = [c[k + 1] for c in part] or [0.0]
            if not min(vals) - tol[k] <= m[k + 1] <= max(vals) + tol[k]:
                out.append(m)
                break
    return out


def check_motion(log: LogFile, chain=None) -> MotionResult:
    r = MotionResult()
    has_chain = chain is not None and getattr(chain, "present", False)
    cmds: dict[str, list] = {}
    meas: dict[str, list] = {}
    for m in log.messages:
        if m.motion is None and m.data is None:
            continue
        if has_chain and id(m) not in chain.matched_ids:
            continue
        if m.motion is not None:
            meas.setdefault(m.topic, []).append((m.log_time, m.motion))
        elif not m.topic.startswith("/quaill/") and may_be_command(m.encoding, m.schema_name, m.data):
            v = command_vector(m.body())
            if v is not None and len(v) == 6:  # angular x y z, linear x y z
                cmds.setdefault(m.topic, []).append((m.log_time, v[3], v[4], v[2]))
    best = None
    placed = {}
    for mt, ms in meas.items():
        stamped = [t - mo[0] for t, mo in ms if mo[0] > 0]
        shift = min(stamped) if len(stamped) == len(ms) else None  # the quickest delivery lines the two clocks up
        placed[mt] = sorted((mo[0] + shift if shift is not None else t, *mo[1:]) for t, mo in ms)
        moving = [x for x in placed[mt] if _moving(x)]
        for ct, cs in cmds.items():
            cs.sort()
            seen = [x for x in moving if cs[0][0] + SLACK_NS <= x[0] <= cs[-1][0] + WINDOW_NS]
            if len(seen) < MIN_MOVING:
                continue
            share = 1 - len(_unexplained(cs, [c[0] for c in cs], seen)) / len(seen)
            count = round(share * len(seen))  # the topic that explains most of the drive, not the one that explains a corner of it perfectly
            if best is None or (count, share) > best[0]:
                best = ((count, share), ct, mt)
    if best is None:
        return r
    (_, r.explained), r.command_topic, r.motion_topic = best
    start = log.start or 0
    if r.explained < MIN_EXPLAINED:
        r.findings.append(Finding("MOTION_NOT_COMPARABLE", "L2", "info", f"only {r.explained:.0%} of the movement on {r.motion_topic} fits the commands on {r.command_topic}, the best match in this log: too little to tell a missing command from a robot that is described differently"))
        return r
    cs, ms = cmds[r.command_topic], placed[r.motion_topic]
    times = [c[0] for c in cs]
    runs: list[list] = []
    for m in _unexplained(cs, times, ms):
        if runs and m[0] - runs[-1][-1][0] < JOIN_NS:
            runs[-1].append(m)
        else:
            runs.append([m])
    for run in runs:
        a, b = run[0][0], run[-1][0]
        if b - a < MIN_RUN_NS or len(run) < 5:
            continue
        i, j = bisect.bisect_left(times, a - WINDOW_NS), bisect.bisect_right(times, b)
        fast, turn = max((abs(x[1]) for x in run)), max((abs(x[3]) for x in run))
        last = cs[bisect.bisect_right(times, a) - 1]
        held = sum(abs(x[1] - last[1]) <= SPEED_TOL and abs(x[2] - last[2]) <= SPEED_TOL and abs(x[3] - last[3]) <= TURN_TOL for x in run) >= 0.8 * len(run)
        if i == j and held:
            r.findings.append(Finding("MOTION_WITHOUT_COMMANDS", "L2", "info", f"between {fmt_rel(a, start)} and {fmt_rel(b, start)} {r.command_topic} is silent while {r.motion_topic} shows the robot still moving as last commanded (up to {fast:.2f} m/s, {turn:.2f} rad/s): the robot kept its last command, or commands are missing from this log", a, b))
        else:
            r.findings.append(Finding("MOTION_UNEXPLAINED", "L2", "warn", f"between {fmt_rel(a, start)} and {fmt_rel(b, start)} the robot moved (up to {fast:.2f} m/s, {turn:.2f} rad/s on {r.motion_topic}) in a way the commands on {r.command_topic} do not explain: commands may be missing from this log, or something else moved the robot. This does not say who or what", a, b))
    return r
