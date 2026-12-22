"""L2 attribution: who was in control, and exactly when it changed.

Reads /quaill/control_mode reports. Each report says what the control mode was from its
timestamp until the next report. If the robot kept logging but the control reports stopped,
the control state is UNKNOWN for that stretch, and the checker says so.
"""
from __future__ import annotations

import bisect
import fnmatch
import statistics
from dataclasses import asdict, dataclass, field

from ..claims import WHO
from ..findings import NS, Finding, fmt_rel
from ..mcapio import CONTROL_TOPIC, HUMAN_MODES, MODE_NAMES, QUAILL_TOPICS, LogFile
from .stick import follow_stick, stick_timed, stick_timing, stick_topics
from .trace import content_key, find_shape, learn_shape, learn_sources, switching, trace_commands

# Topics that carry a human's commands. A profile can override; these are the usual ROS names.
DEFAULT_OPERATOR_PATTERNS = ["*teleop*", "*joy*", "*remote*", "*manual*", "*operator*"]
CLAIM_SLACK_NS = 5 * NS
MIN_DISTINCT_OPERATOR_MSGS = 5  # a parked joystick repeats one message; a human produces many different ones


@dataclass
class Segment:
    t_start: int
    t_end: int
    mode: int | None  # None = unknown
    mode_name: str
    operator_ref: str | None
    reason: str | None
    chained: bool | None = None  # None: no chain in the log; False: the report behind this segment has no chain link

    @property
    def who(self) -> str:
        if self.mode is None:
            return "unknown"
        if self.mode in HUMAN_MODES:
            return "human"
        if self.mode in (1, 2, 3):
            return "autonomous"
        return "nobody"

    def to_dict(self) -> dict:
        d = asdict(self)
        d["who"] = self.who
        return d


@dataclass
class ControlResult:
    present: bool = False
    heartbeat_ns: int | None = None
    segments: list[Segment] = field(default_factory=list)
    handovers: list[dict] = field(default_factory=list)
    operator_topics: list[str] = field(default_factory=list)
    traced_operator_topics: list[str] = field(default_factory=list)  # found by following the commands, not by name
    from_claims: bool = False  # the timeline is somebody's account, not the log's
    findings: list[Finding] = field(default_factory=list)

    def who_at(self, t: int) -> Segment | None:
        for s in self.segments:
            if s.t_start <= t < s.t_end or (s is self.segments[-1] and t == s.t_end):
                return s
        return None


def check_control(log: LogFile, operator_patterns: list[str] | None = None, signed_time: dict[int, int] | None = None, chain=None, claims=None) -> ControlResult:
    """signed_time: id(message) -> the time the chain's signed recv_time gives it (chain.py). A message in it is
    placed by that time, not by the bag's log_time, so moving messages in bag time changes nothing here.
    chain: the ChainResult, when there is one. A message on a topic the chain node was subscribed to that has no
    link was never seen by it (added afterwards, or written while the node was down); such a message is reported
    by the chain check and is not evidence here."""
    r = ControlResult()
    F = r.findings
    start, end = log.start, log.end
    st = signed_time or {}
    T = lambda m: st.get(id(m), m.log_time)
    has_chain = chain is not None and chain.present

    def unseen(m) -> bool:
        # with a chain in the log, a message without a link is the file holder's word, whatever its topic: a claimant
        # can plant command traffic on a topic name the chain never covered just as easily as on one it did
        return has_chain and id(m) not in chain.matched_ids
    pats = [p.lower() for p in (operator_patterns or DEFAULT_OPERATOR_PATTERNS)]
    r.operator_topics = sorted(t for t in log.topic_counts if t not in QUAILL_TOPICS and any(fnmatch.fnmatch(t.lower(), p) for p in pats))
    if has_chain:
        never = [t for t in r.operator_topics if t not in chain.chained_topics]
        if never:
            F.append(
                Finding(
                    "OPERATOR_TOPIC_UNCHAINED",
                    "L2",
                    "warn",
                    f"operator command topic(s) {', '.join(never)} carry {sum(log.topic_counts[t] for t in never)} message(s) but not one chain link: the chain node never covered them, so their traffic is not evidence of who drove "
                    "(anyone holding the file could have added it); a recorder must chain every topic a human could command through",
                )
            )

    def name_sources(tr) -> None:
        """Nobody said when a human drove, so there is nothing to learn the human's topic from. Say what steered the robot."""
        n = len(tr.moving)
        parts = [f"{s} for {len(h) / n:.0%} (first at {fmt_rel(h[0][0], start)}, last at {fmt_rel(h[-1][0], start)})" for s, h in sorted(tr.hits.items(), key=lambda x: -len(x[1])) if len(h) >= max(MIN_DISTINCT_OPERATOR_MSGS, 0.02 * n)] if tr.sink else []
        if parts:
            F.append(Finding("COMMAND_SOURCES", "L2", "info", f"{tr.sink} repeated the commands of {', '.join(parts)} of its movement: whose topics these are is not something the log says. Ask, or give an account of who was driving when (--claims) to hold against it"))

    reports = []
    malformed = 0
    for m in log.by_topic(CONTROL_TOPIC):
        d = m.body()
        if not isinstance(d, dict) or not isinstance(d.get("mode"), int):
            malformed += 1
            continue
        # CDR has no null: an empty string means "no operator" / "no reason"
        reports.append((T(m), d["mode"], d.get("operator_ref") or None, d.get("reason") or None, None if not has_chain else not unseen(m)))
    if malformed:
        F.append(Finding("CONTROL_MALFORMED", "L2", "warn", f"{malformed} control report(s) could not be parsed"))
    claimed: list[Segment] = []
    if claims is not None and reports:
        F.append(Finding("CLAIMS_NOT_USED", "L2", "warn", f"this log carries its own control reports; the account in {claims.path} was not compared with them"))
    elif claims is not None:
        r.from_claims = True
        t = start
        for a, b, who, op in claims.spans:
            if a > t:
                claimed.append(Segment(t, a, None, "UNKNOWN", None, "not covered by the account"))
            claimed.append(Segment(a, b, WHO[who], {"human": "MANUAL", "autonomous": "AUTONOMOUS", "nobody": "NO_COMMAND"}.get(who, "UNKNOWN"), op, "claimed"))
            t = b
        if t < end:
            claimed.append(Segment(t, end, None, "UNKNOWN", None, "not covered by the account"))
        F.append(Finding("CONTROL_CLAIMED", "L2", "info", f"who was in control comes from {claims.path} ({claims.kind}), not from this log: it was held against the log's commands, which can contradict it but not prove it"))
    if not reports and not claimed:
        F.append(Finding("CONTROL_ABSENT", "L2", "info", f"no {CONTROL_TOPIC} channel: who was in control cannot be determined from this log"))
        tr = trace_commands(log.messages, T, unseen)
        name_sources(tr)
        for topic, stick in stick_topics(log.messages, T, unseen).items():
            hit = follow_stick(stick, tr, [(start, end)])
            if not hit:
                timed = stick_timed(stick, tr, [(start, end)])
                if timed and timed[3]:
                    F.append(Finding("STICK_TIMED", "L2", "info", f"the commands on {timed[0]} were made by the joystick on {topic} between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b, _ in timed[3][:8])}: their changes came within 2 ms after a stick message ({timed[1]:.0%}, against {timed[2]:.0%} when moved by a few ms). Whoever held that stick was driving then"))
            if hit:
                verdict, via, share, chance = stick_timing(stick, tr, hit[1])
                how = {"caused": f": whoever held that stick was driving then (the commands on {via} came within 2 ms of its messages, {share:.0%} against {chance:.0%} when moved by a few ms)",
                       "not shown": ": probably whoever held that stick was driving then; the commands' timing does not confirm it (a teleop node on its own timer, or somebody copying the robot)"}.get(verdict, ": whoever held that stick was driving then")
                F.append(Finding("STICK_FOLLOWED", "L2", "info", f"{hit[0]} followed the joystick on {topic} between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b in hit[1][:8])}{how}"))
        return r
    def timeline() -> list[Segment]:
        reports.sort(key=lambda x: x[0])

        # What counts as "the robot was still running"? Any non-Quaill message.
        activity = sorted(T(m) for m in log.messages if m.topic not in QUAILL_TOPICS)

        # Heartbeat: how often does this recorder repeat the control state?
        if len(reports) >= 3:
            gaps = [b[0] - a[0] for a, b in zip(reports, reports[1:]) if b[0] > a[0]]
            r.heartbeat_ns = int(statistics.median(gaps)) if gaps else None
        threshold = max(3 * r.heartbeat_ns, 5 * NS) if r.heartbeat_ns else None

        def active_between(a: int, b: int) -> tuple[int, int] | None:
            """First and last activity timestamps inside (a, b), or None."""
            import bisect

            i = bisect.bisect_right(activity, a)
            j = bisect.bisect_left(activity, b)
            if i < j:
                return activity[i], activity[j - 1]
            return None

        # Operator must be named (pseudonymously) whenever a human is in control.
        for t, mode, op, _, _ in reports:
            if mode in HUMAN_MODES and not op:
                F.append(Finding("OPERATOR_MISSING", "L2", "fail", f"control was MANUAL at {fmt_rel(t, start)} but no operator reference was recorded", t, t))
                break  # one finding per log is enough; the timeline shows the rest

        # Build the timeline.
        segs: list[Segment] = []
        if activity and threshold and activity[0] < reports[0][0] - threshold:
            segs.append(Segment(activity[0], reports[0][0], None, "UNKNOWN", None, "robot was logging before the first control report"))
            F.append(Finding("CONTROL_UNKNOWN", "L2", "fail", f"robot was logging from {fmt_rel(activity[0], start)} but the first control report is at {fmt_rel(reports[0][0], start)}", activity[0], reports[0][0]))
        for i, (t, mode, op, reason, chained) in enumerate(reports):
            t_next = reports[i + 1][0] if i + 1 < len(reports) else max(end, t)
            seg_end = t_next
            unknown = None
            if threshold and t_next - t > threshold:
                act = active_between(t + threshold, t_next)
                if act:
                    seg_end = t + threshold
                    unknown = Segment(seg_end, t_next, None, "UNKNOWN", None, "control reports stopped while the robot kept logging")
            if segs and segs[-1].mode == mode and segs[-1].operator_ref == op and segs[-1].t_end == t:
                segs[-1].t_end = seg_end
                if chained is False:
                    segs[-1].chained = False
            else:
                segs.append(Segment(t, seg_end, mode, MODE_NAMES.get(mode, f"MODE_{mode}"), op, reason, chained))
            if unknown:
                segs.append(unknown)
                F.append(
                    Finding(
                        "CONTROL_UNKNOWN",
                        "L2",
                        "fail",
                        f"control reports stopped after {fmt_rel(t, start)} ({MODE_NAMES.get(mode, mode)}"
                        + (f", operator {op}" if op else "")
                        + f") while the robot kept logging until {fmt_rel(t_next, start)}: who was in control is unknown for that stretch",
                        seg_end,
                        t_next,
                    )
                )
        return segs

    r.present = True
    segs = timeline() if reports else claimed
    r.segments = segs
    tr = trace_commands(log.messages, T, unseen)
    slack = CLAIM_SLACK_NS if r.from_claims else 0  # people round their times

    # The recorder can lie by omission: a human drives through a channel the mode flag does not watch.
    # Human command traffic during a stretch reported as not-human is the visible trace of that.
    if r.operator_topics:
        op = sorted((T(m), content_key(m)) for m in log.messages if m.topic in r.operator_topics and not unseen(m))
        if r.from_claims:  # an account from outside is contradicted by commands the motors followed, not by a stick somebody touched
            op = sorted(h for t in r.operator_topics for h in tr.hits.get(t, []))
        unseen_ops = sum(1 for m in log.messages if m.topic in r.operator_topics and unseen(m))
        op_times = [t for t, _ in op]
        # Consecutive not-human segments count as one stretch: a mode source that flaps between AUTONOMOUS sub-modes
        # (or between operators of an empty seat) every half second would otherwise keep each segment under the bar.
        stretches: list[list] = []  # [t_start, t_end, mode names]
        for s in segs:
            if s.who in ("human", "unknown"):
                continue
            if stretches and stretches[-1][1] == s.t_start:
                stretches[-1][1] = s.t_end
                if s.mode_name not in stretches[-1][2]:
                    stretches[-1][2].append(s.mode_name)
            else:
                stretches.append([s.t_start, s.t_end, [s.mode_name]])
        for t_start, t_end, names in stretches:
            t_start, t_end = t_start + slack, t_end - slack
            i, j = bisect.bisect_left(op_times, t_start), bisect.bisect_left(op_times, t_end)
            if j - i == 0:
                continue
            distinct = len({h for _, h in op[i:j]})
            if distinct >= MIN_DISTINCT_OPERATOR_MSGS:
                F.append(
                    Finding(
                        "CONTROL_INCONSISTENT",
                        "L2",
                        "fail",
                        f"{j - i} operator command message(s) ({distinct} distinct) on {', '.join(r.operator_topics)} between {fmt_rel(op_times[i], start)} and {fmt_rel(op_times[j - 1], start)} "
                        f"while control was reported {' / '.join(names)}: the control report does not match the robot's own command traffic"
                        + (f" ({unseen_ops} command message(s) without a chain link were not counted; the chain check reports them)" if unseen_ops else ""),
                        op_times[i],
                        op_times[j - 1],
                    )
                )

    # The same question without trusting topic names: a robot whose human topic is called /assist/cmd_vel must not pass
    # because nobody listed that word.
    human = [(s.t_start + slack, s.t_end - slack) for s in segs if s.who == "human" and s.t_end - s.t_start > 2 * slack]
    other: list[tuple[int, int]] = []
    for s in segs:
        if s.who in ("human", "unknown"):
            continue
        if other and other[-1][1] == s.t_start:
            other[-1] = (other[-1][0], s.t_end)
        else:
            other.append((s.t_start, s.t_end))
    other = [(a + slack, b - slack) for a, b in other if b - a > 2 * slack]
    if r.from_claims and not human:
        name_sources(tr)
    for topic, stick in stick_topics(log.messages, T, unseen).items() if other else ():
        if topic in r.operator_topics:
            continue  # looked at above
        hit = follow_stick(stick, tr, other)
        if not hit:
            timed = stick_timed(stick, tr, other)
            for a, b, n in timed[3] if timed else ():
                F.append(
                    Finding(
                        "CONTROL_SUSPECT",
                        "L2",
                        "warn",
                        f"between {fmt_rel(a, start)} and {fmt_rel(b, start)}, while control was reported as not human, {n} changes of the commands on {timed[0]} came within 2 ms after a message from the joystick on {topic}: the stick made them ({timed[1]:.0%} of that topic's changes in such stretches sit that close, against {timed[2]:.0%} when moved by a few ms), and they moved the way the stick moved. Somebody holding that stick was driving, or software was publishing joystick messages. Less likely but possible on an honest robot: a node that re-sends a command nobody recorded each time a joystick message arrives, or one driver thread reading the joystick and a sensor the planner reacts to. Look at this stretch",
                        a,
                        b,
                    )
                )
            continue
        verdict, via, share, chance = stick_timing(stick, tr, hit[1])
        why = {"caused": f"and the commands were timed by it: {share:.0%} of the changes on {via} came within 2 ms after a stick message, against {chance:.0%} when moved by a few ms, so the stick made them",
               "not shown": f"but the commands' timing does not show that the stick made them ({share:.0%} within 2 ms of a stick message, {chance:.0%} when moved by a few ms): a teleop node sending on its own timer looks like this, and so does somebody copying the robot on a stick that is not hooked up"}.get(verdict, "(the timing could not tell whether the stick made the commands)")
        for a, b in hit[1]:
            F.append(
                Finding(
                    "CONTROL_SUSPECT",
                    "L2",
                    "warn",
                    f"{hit[0]} followed the joystick on {topic} between {fmt_rel(a, start)} and {fmt_rel(b, start)} (one axis, one scale, one delay) while control was reported as not human, {why}. Somebody holding that stick was driving, or software was publishing joystick messages. Look at this stretch",
                    a,
                    b,
                )
            )
    shared: list[str] = []
    if tr.sink:
        mine, shared, learned = learn_sources(tr, human, other)
        r.traced_operator_topics = mine
        for topic in mine:
            if topic in r.operator_topics:
                continue  # the check above already looked at it
            hits = tr.hits[topic]
            ts = [t for t, _ in hits]
            for a, b in other:
                part = hits[bisect.bisect_left(ts, a + NS // 2) : bisect.bisect_left(ts, b - NS // 2)]
                distinct = len({v for _, v in part})
                if distinct < MIN_DISTINCT_OPERATOR_MSGS:
                    continue
                F.append(
                    Finding(
                        "CONTROL_INCONSISTENT",
                        "L2",
                        "fail",
                        f"{topic} is the topic {tr.sink} repeated while a human was reported in control, and {tr.sink} repeated {len(part)} of its commands ({distinct} distinct) again "
                        f"between {fmt_rel(part[0][0], start)} and {fmt_rel(part[-1][0], start)} while control was reported as not human: the control report does not match the robot's own command traffic",
                        part[0][0],
                        part[-1][0],
                    )
                )
        came_back = {t: iv for t in shared if (iv := switching(tr, t, human, other))} if not mine else {}
        if came_back:
            topic, spans = max(came_back.items(), key=lambda x: sum(b - a for a, b in x[1]))
            r.traced_operator_topics = [topic]
            for a, b in spans:
                F.append(
                    Finding(
                        "CONTROL_SUSPECT",
                        "L2",
                        "warn",
                        f"{topic} is what {tr.sink} followed while a human was reported in control. While control was reported as not human, {tr.sink} ran on something else for part of the time "
                        f"but followed {topic} again between {fmt_rel(a, start)} and {fmt_rel(b, start)}. Either the human was driving, or this robot also sends its own commands through {topic}: look at this stretch",
                        a,
                        b,
                    )
                )
        elif shared and not mine:
            F.append(
                Finding(
                    "COMMAND_SOURCE_SHARED",
                    "L2",
                    "info",
                    f"{', '.join(shared)} feeds {tr.sink} both while a human was reported in control and while not: the human's commands cannot be told apart from the robot's by following them",
                )
            )
    # Commands reshaped on the way (smoothed, limited, scaled): follow their shape instead of their numbers.
    if human and not r.traced_operator_topics and len(tr.all) >= 2:
        fits = []
        active = {k: len({t // NS for t, _ in v}) for k, v in tr.all.items()}  # the motors' topic is busy whoever drives
        for out in tr.all:
            for topic in tr.all:
                if topic != out and active[out] >= active[topic] and topic not in shared:
                    shape = learn_shape(tr.all[topic], tr.all[out], human)
                    if shape is not None and shape.gain != (0.0, 0.0):
                        fits.append((shape.fit, topic, out, shape))
        if fits:
            _, topic, out, shape = max(fits)
            found = [(a, b, iv) for a, b in other for iv in find_shape(shape, tr.all[topic], tr.all[out], a, b)]
            total = sum(b - a for a, b in other)
            if sum(iv[1] - iv[0] for _, _, iv in found) > 0.5 * total:
                F.append(Finding("COMMAND_SOURCE_SHARED", "L2", "info", f"{topic} shapes {out} both while a human was reported in control and while not: the human's commands cannot be told apart from the robot's by following them"))
            else:
                r.traced_operator_topics = [topic]
                for _, _, (a, b) in found:
                    F.append(
                        Finding(
                            "CONTROL_SUSPECT",
                            "L2",
                            "warn",
                            f"while a human was reported in control {out} followed {topic} (delayed, smoothed or scaled, {shape.fit:.0%} of its variation), and it follows {topic} the same way "
                            f"between {fmt_rel(a, start)} and {fmt_rel(b, start)} while control was reported as not human. Similar shape is weaker evidence than identical commands: look at this stretch",
                            a,
                            b,
                        )
                    )
    if human and not r.traced_operator_topics and not r.operator_topics and not any(f.code == "COMMAND_SOURCE_SHARED" for f in F):
        F.append(
            Finding(
                "OPERATOR_INPUT_UNTRACED",
                "L2",
                "info",
                "a human was reported in control, but no recorded topic could be identified as carrying their commands: a human driving while the reports say otherwise would not be noticed in this log",
            )
        )

    # Handovers: every change of who (human / autonomous / nobody / unknown).
    for a, b in zip(segs, segs[1:]):
        if a.who != b.who or a.operator_ref != b.operator_ref:
            r.handovers.append(
                {
                    "t": b.t_start,
                    "from": a.mode_name + (f" ({a.operator_ref})" if a.operator_ref else ""),
                    "to": b.mode_name + (f" ({b.operator_ref})" if b.operator_ref else ""),
                    "reason": b.reason,
                }
            )
    return r
