"""Did the robot move the way its recorded commands say it should?

Wheel odometry is a second witness inside an ordinary log: no Quaill Records channel is needed. If the robot moves in a way
none of the recorded commands of the last second explains, then either commands are missing from the log, or
something else moved the robot (a person, a slope, a second driver whose commands were not recorded). The check
says "not explained" and stops there: movement alone never proves who drove.

Messages can reach the recorder seconds late over a wireless link, so measurements are placed by the time they were taken
(header stamp), not the time they were received. This is a warning, never a failure.
"""
from __future__ import annotations

import bisect
import json
import math
import struct
from dataclasses import dataclass, field

from ..findings import NS, Finding, fmt_rel
from ..mcapio import LogFile
from .trace import command_vector, may_be_command

WINDOW_NS = NS  # a movement may answer any command of the last second (motors ramp, links delay)
SLACK_NS = NS // 20
SPEED_TOL, TURN_TOL = 0.05, 0.15  # m/s, rad/s
MIN_RUN_NS = NS // 2
OVERSHOOT = 0.15  # of the top commanded speed: motors overshoot, tracks slip
OFTEN, OFTEN_EVERY_NS = 3, 180 * NS  # this many stretches, and one per 3 minutes or more: the robot is like that, no single stretch stands out
LEADS = tuple(NS * ms // 1000 for ms in (0, 50, 100, 200, 400))  # how far ahead of the movement a command may be
JOIN_NS = NS // 2
MIN_MOVING = 60  # measurements with movement needed before anything is said
STOPPED = 0.25  # of the movement, while every command of the last second said stop
MIN_EXPLAINED = 0.7  # below this the two topics simply do not describe the same thing (units, frames, another robot)


def measured_imu(encoding: str, schema_name: str | None, data: bytes) -> tuple[float, ...] | None:
    """turning x, y, z (rad/s) and acceleration x, y, z from a sensor_msgs/Imu message. Its 37 numbers stand at the end, whatever the header is"""
    if not schema_name or schema_name.rsplit("/", 1)[-1] != "Imu" or not schema_name.startswith("sensor_msgs") or encoding not in ("cdr", "ros1") or not 296 <= len(data) <= 4096:
        return None
    v = struct.unpack((">" if encoding == "cdr" and not data[1] & 1 else "<") + "37d", data[-296:])
    return (*v[13:16], *v[25:28])


def measured_place(encoding: str, schema_name: str | None, data: bytes) -> tuple[float, float, float] | None:
    """x, y (m) and heading (rad) from a nav_msgs/Odometry message: 85 numbers at its end, the position first"""
    if not schema_name or schema_name.rsplit("/", 1)[-1] != "Odometry" or not schema_name.startswith("nav_msgs") or encoding not in ("cdr", "ros1") or not 680 <= len(data) <= 4096:
        return None
    x, y, _, a, b, c, w = struct.unpack_from((">" if encoding == "cdr" and not data[1] & 1 else "<") + "7d", data, len(data) - 680)
    out = (x, y, math.atan2(2 * (w * c + a * b), 1 - 2 * (b * b + c * c)))
    return out if all(map(math.isfinite, out)) else None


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


def _is_measurement(cmds, times, meas) -> bool:
    """A command comes before the movement. A speed that fits the movement best at the same moment or later was measured,
    not commanded: many robots publish their own speed as the same message type as a command."""
    use = meas[:: len(meas) // 2000 + 1]

    def off(d: int) -> float:
        n = total = 0
        for m in use:
            i = bisect.bisect_right(times, m[0] - d) - 1
            if i >= 0 and m[0] - d - times[i] <= WINDOW_NS:
                n += 1
                total += sum(abs(cmds[i][k] - m[k]) for k in (1, 2, 3))
        return total / n if n >= MIN_MOVING // 2 else float("inf")

    return min(off(-d) for d in LEADS) < 0.8 * min(off(d) for d in LEADS if d)


def _unexplained(cmds, times, meas):
    """measurements that no command of the last second accounts for; ramps between two commands count as explained"""
    out = []
    top = [max(abs(c[k]) for c in cmds) for k in (1, 2, 3)]
    tol = (max(SPEED_TOL, OVERSHOOT * top[0]), max(SPEED_TOL, OVERSHOOT * top[1]), max(TURN_TOL, OVERSHOOT * top[2]))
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
        elif not m.topic.startswith("/quaill/") and m.topic not in log.own_commands and may_be_command(m.encoding, m.schema_name, m.data):
            v = command_vector(m.body())
            if v is not None and len(v) == 6:  # angular x y z, linear x y z
                cmds.setdefault(m.topic, []).append((m.log_time, v[3], v[4], v[2]))
    own = [(m.log_time, 0.0, *v) for m in log.messages if m.topic in log.own_commands and (v := command_vector(m.body()))]  # in units of their own, but they do move it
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
            if share >= MIN_EXPLAINED and _is_measurement(cs, [c[0] for c in cs], seen):
                continue
            count = round(share * len(seen))  # the topic that explains most of the drive, not the one that explains a corner of it perfectly
            if best is None or (count, share) > best[0]:
                best = ((count, share), ct, mt)
    if best is None:
        return r
    (_, r.explained), r.command_topic, r.motion_topic = best
    start = log.start or 0
    if r.explained < MIN_EXPLAINED:
        cs, times = cmds[r.command_topic], [c[0] for c in cmds[r.command_topic]]
        ms = [x for x in placed[r.motion_topic] if _moving(x) and times[0] + SLACK_NS <= x[0] <= times[-1] + SLACK_NS]
        part = [(x, cs[bisect.bisect_left(times, x[0] - WINDOW_NS) : bisect.bisect_right(times, x[0] + SLACK_NS)]) for x in ms]
        busy = sorted(c[0] for v in (*cmds.values(), own) for c in v if any(abs(x) > 1e-3 for x in c[1:]))  # on any topic
        still = [x for x, near in part if near and bisect.bisect_left(busy, x[0] - WINDOW_NS) == bisect.bisect_right(busy, x[0] + SLACK_NS)]
        if len(still) >= max(MIN_MOVING, STOPPED * len(ms)):
            r.findings.append(Finding("MOTION_WHILE_STOPPED", "L2", "warn", f"the robot moved on {r.motion_topic} between {fmt_rel(still[0][0], start)} and {fmt_rel(still[-1][0], start)} while every command that could be read, on {r.command_topic} and elsewhere, said stop ({len(still) / len(ms):.0%} of its movement): other commands moved it that aren't in this log, or something pushed it, or these commands were changed", still[0][0], still[-1][0]))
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
    runs = [x for x in runs if x[-1][0] - x[0][0] >= MIN_RUN_NS and len(x) >= 5]
    if len(runs) >= OFTEN and (times[-1] - times[0]) / len(runs) <= OFTEN_EVERY_NS:
        long_ = sorted(sorted(runs, key=lambda x: x[0][0] - x[-1][0])[:3])
        r.findings.append(Finding("MOTION_LOOSE", "L2", "info", f"{r.motion_topic} moved in a way {r.command_topic} does not explain {len(runs)} times, all through the log ({r.explained:.0%} of the movement is explained): this robot follows those commands loosely (slip, overshoot, commands changed on the way), so a missing command would not stand out. The longest: " + ", ".join(f"{fmt_rel(x[0][0], start)} to {fmt_rel(x[-1][0], start)}" for x in long_), runs[0][0][0], runs[-1][-1][0]))
        return r
    for run in runs:
        a, b = run[0][0], run[-1][0]
        i, j = bisect.bisect_left(times, a - WINDOW_NS), bisect.bisect_right(times, b)
        fast, turn = max((abs(x[1]) for x in run)), max((abs(x[3]) for x in run))
        last = cs[bisect.bisect_right(times, a) - 1]
        held = sum(abs(x[1] - last[1]) <= SPEED_TOL and abs(x[2] - last[2]) <= SPEED_TOL and abs(x[3] - last[3]) <= TURN_TOL for x in run) >= 0.8 * len(run)
        if i == j and held:
            r.findings.append(Finding("MOTION_WITHOUT_COMMANDS", "L2", "info", f"between {fmt_rel(a, start)} and {fmt_rel(b, start)} {r.command_topic} is silent while {r.motion_topic} shows the robot still moving as last commanded (up to {fast:.2f} m/s, {turn:.2f} rad/s): the robot kept its last command, or commands are missing from this log", a, b))
        else:
            r.findings.append(Finding("MOTION_UNEXPLAINED", "L2", "warn", f"between {fmt_rel(a, start)} and {fmt_rel(b, start)} the robot moved (up to {fast:.2f} m/s, {turn:.2f} rad/s on {r.motion_topic}) in a way the commands on {r.command_topic} do not explain: commands may be missing from this log, or something else moved the robot. This does not say who or what", a, b))
    return r
