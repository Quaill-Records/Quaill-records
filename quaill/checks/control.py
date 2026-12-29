"""L2 attribution: who was in control, and exactly when it changed.

Reads /quaill/control_mode reports. Each report says what the control mode was from its
timestamp until the next report. If the robot kept logging but the control reports stopped,
the control state is UNKNOWN for that stretch, and the checker says so.
"""
from __future__ import annotations

import bisect
import fnmatch
import statistics
from collections import Counter
from dataclasses import asdict, dataclass, field

from ..claims import WHO
from ..findings import NS, Finding, fmt_rel
from ..mcapio import CONTROL_TOPIC, HUMAN_MODES, MODE_NAMES, QUAILL_TOPICS, LogFile
from .heeded import heeded, known, no_joystick, only_speed
from .leadarm import arm_commands, arm_rows, held_arms
from .leadarm import spans as arm_spans
from .seams import planned
from .stickblend import blended
from .stickfed import fed
from .stickmotor import motor_topics, stick_moved
from .stickmotor import motors as follows_stick
from .stickgrid import ONE_GRID, grid_stretches
from .stickpush import pushed, repeats
from .stick import follow_stick, stick_timed, stick_timing, stick_topics
from .trace import EDGE_NS, content_key, find_shape, learn_shape, learn_sources, moving_runs, switching, trace_commands, with_motors

# Topics that carry a human's commands. A profile can override; these are the usual ROS names.
DEFAULT_OPERATOR_PATTERNS = ["*teleop*", "*joy*", "*remote*", "*manual*", "*operator*"]
CLAIM_SLACK_NS = 5 * NS
TOUCHED = 0.05  # of an axis' range: further from its rest than an untouched stick drifts
FEW_REPORTS_NS = 10 * NS  # how long one or two mode reports are believed
MIN_DISTINCT_OPERATOR_MSGS = 5  # a parked joystick repeats one message; a human produces many different ones


def fed_words(stick: str, taps) -> str:
    topic, share, moved, _ = taps
    return f"{topic} is made by the joystick on {stick}: over the whole log the same stick position gives the same command in {share:.0%} of comparisons ({moved:.0%} with the stick moved in time)"



def push_words(stick: str, hit) -> str:
    topic, (seen, began, ways, agree), _ = hit
    return f"{topic} is made by the joystick on {stick}: over the whole log at least 95% of its movement is around pushes of that stick and starts with one, {began} of {seen} pushes started it, and {agree} of {ways} times it went the way the stick was pushed"


def blend_words(stick: str, mix) -> str:
    topic, other, share, _ = mix
    return f"{topic} is {share:.0%} of {other} while the joystick on {stick} rests, and when it is pushed the rest of {topic} goes with the stick: the robot adds a person's commands to its own"


def step_words(topic: str, steps) -> str:
    if len(steps) > 3:
        return f"{topic} looks driven by hand: {steps[3]}"
    return f"the speeds on {topic} are evenly spaced ({steps[1]} of {steps[2]} different values), as many steps as a gamepad's stick has and shifted the way its dead zone shifts them. A planner's numbers normally have no such steps"


DOUBT = {
    "another": "the commands on {topic} were made by the joystick messages on {stick}, but {other} sent different commands at the same time, and {why}",
    "named": "commands came on {topic}, which has a name that people use for a person's commands, but {other} sent different commands at the same time, and {why}",
    "unseen": "the commands on {topic} look made with a joystick that isn't in this log, but {other} sent different commands at the same time, and {why}",
    "unmatched": "the joystick on {stick} was moved, and no command in this log could be matched to it: the robot ignored it, or the commands were changed too much on the way, for example by a slow acceleration limit",
    "speed": "the one trigger that moves on {stick} made the commands on {topic} larger and smaller, while they turned both ways: a person may have limited the speed, and something else chose the direction",
    "program": "the commands on {topic} go with the joystick-type messages on {stick}, but those have no buttons and never rest in one place. A program's own numbers often look like that, and a joystick rarely does. Ask what publishes {stick}",
    "name": "{topic} is the only topic with drive commands, and its name is one that people use for a person's commands. A name alone doesn't show who sent them",
    "steps": "the speeds on {topic} are evenly spaced from the lowest, below zero, to the highest: software that picks from a list of about 256 speeds, as some learned policies do, looks like that. A gamepad can, but its dead zone nearly always shifts the two directions apart",
}


@dataclass
class Doubt:
    """something looks like a person, and the log doesn't show whether it drove the robot"""
    t_start: int
    t_end: int
    kind: str  # of DOUBT
    topic: str
    stick: str = ""
    words: str = ""


def merge(cuts: list[tuple[int, int]]) -> list[tuple[int, int]]:
    out: list[tuple[int, int]] = []
    for a, b in sorted(cuts):
        if out and a <= out[-1][1]:
            out[-1] = (out[-1][0], max(b, out[-1][1]))
        else:
            out.append((a, b))
    return out


def held_words(h: dict) -> str:
    how = "that arm's own motors were not moving it, while the robot's did the work" if not h["commands"] else f"{h['copied']:.0%} of the changed commands on {h['commands']} are its readings to the last digit" if h["copied"] >= 0.5 else f"the commands on {h['commands']} carry its sensor jitter"
    return f"{h['robot']} repeats the motion of a second measured arm, {h['arm']}, {h['lag_s'] * 1000:.0f} ms later, and {how}"


def repeat_words(stick: str, hit) -> str:
    topic, late, share = hit
    return f"the joystick messages on {stick} hold the same numbers as commands sent on {topic} {late * 1000:.0f} ms EARLIER ({share:.0%} of them). A hand cannot do that. Either software shows the robot's own commands as a joystick, or the joystick recording is late: a wrong clock, or times that were changed. If it is late, that stick made the commands. Ask what publishes {stick}"


def planned_arms(joints: dict, arms: list[str]) -> list[dict]:
    out = [{"topic": t, **p} for t in arms if (p := planned([(row[0], row[1]) for row in joints[t]]))]
    return sorted(out, key=lambda p: (-p["sure"], p["topic"]))


def planned_words(p: dict) -> str:
    return f"the motion on {p['topic']} jolts every {p['steps']} messages ({p['seconds']:.2g} s), over and over. Software that plans several steps at once does that, and no recording of a person did so far"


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
    # (start, end, command topic, "stick" | "shared" | "steps", joystick topic or ""): when a person seems to have driven, from the commands alone
    driven: list[tuple[int, int, str, str, str]] = field(default_factory=list)
    operator_cuts: list[tuple[int, int]] = field(default_factory=list)  # when messages on a person's command topics came while the report said software
    arms: list[str] = field(default_factory=list)  # topics of a moving arm
    planned: list[dict] = field(default_factory=list)  # arm topics whose motion was worked out in pieces of a fixed length (seams.py): {"topic", "steps", "seconds", "sure", "with", "without"}
    wheels: bool = False  # drive commands moved the robot
    stick_loose: list[tuple[int, int, str]] = field(default_factory=list)  # (start, end, topic): a joystick was moved, and no command in the log could be matched to it
    seconded: bool = False  # while the reports said a person drove, there were a person's commands in the log too
    doubts: list[Doubt] = field(default_factory=list)  # neither a driver nor cleared; checks/heeded.py
    moving: list[tuple[int, int]] = field(default_factory=list)  # when commands were moving the robot, where the log shows which topic is the motors'
    findings: list[Finding] = field(default_factory=list)

    def who_at(self, t: int) -> Segment | None:
        for s in self.segments:
            if s.t_start <= t < s.t_end or (s is self.segments[-1] and t == s.t_end):
                return s
        return None


def _touched(messages) -> set[int]:
    """joystick messages in which somebody was at the stick: an axis away from where it rests, or another button than usual.
    A stick that nobody holds drifts by a step now and then, and that is not a hand"""
    by: dict[str, list] = {}
    for m in messages:
        b = m.body() if m.data is not None and (m.schema_name or "").rsplit("/", 1)[-1].lower() == "joy" else None
        if isinstance(b, dict) and isinstance(b.get("axes"), (list, tuple)):
            by.setdefault(m.topic, []).append((id(m), tuple(b["axes"]), tuple(b.get("buttons") or ())))
    out = set()
    for rows in by.values():
        axes, buttons = Counter(a for _, a, _ in rows), Counter(k for _, _, k in rows)
        rest, usual = axes.most_common(1)[0][0], buttons.most_common(1)[0][0]
        out |= {i for i, a, k in rows if k != usual or len(a) != len(rest) or any(abs(x - y) > TOUCHED for x, y in zip(a, rest))}
        out |= {-i for i, _, _ in rows}  # known to be a joystick's
    return out


def _pushes(times) -> list[tuple[int, int]]:
    out: list[list[int]] = []
    for t in sorted(times):
        if out and t - out[-1][1] <= 2 * NS:
            out[-1][1] = t
        else:
            out.append([t, t])
    return [(a, b) for a, b in out]


def _is_word(m) -> bool:
    """text and sensor readings don't drive anything, whatever their topic is called"""
    kind = (m.schema_name or "").replace("/msg/", "/")
    return kind == "std_msgs/String" or (kind.startswith("sensor_msgs/") and not kind.endswith("/Joy")) or kind.startswith("diagnostic_msgs/")


def who_writes(tr, sticks: dict, operator: list[str], topics, motors: set[str] | None = None, person: set[str] | None = None, software: set[str] | None = None) -> tuple:
    """The one place where it is decided which topic reaches the motors, and which topics are a person's or a program's.
    None: as the log shows, by who repeats whom and by the topics' names. Otherwise somebody who knows the robot said it (setup.py),
    and that goes before both. Gives back (commands with the motors' topic, joysticks to look at, the operator's topics)."""
    person, software = person or set(), software or set()
    return (with_motors(tr, motors) if motors else tr,
            {t: s for t, s in sticks.items() if t not in software},
            sorted((set(operator) | person & (set(tr.all) | set(sticks))) - software))  # a topic without commands, such as odometry, is nobody's driving, whatever the file says


def check_control(log: LogFile, operator_patterns: list[str] | None = None, signed_time: dict[int, int] | None = None, chain=None, claims=None, motors: set[str] | None = None, person: set[str] | None = None, software: set[str] | None = None) -> ControlResult:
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
    tr = trace_commands(log.messages, T, unseen)
    tr, sticks, r.operator_topics = who_writes(tr, stick_topics(log.messages, T, unseen), r.operator_topics, log.topic_counts, motors, person, software)
    person, software = person or set(), software or set()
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
        parts = []
        for src, h in sorted(tr.hits.items(), key=lambda x: -len(x[1])) if tr.sink else ():
            if len(h) < max(MIN_DISTINCT_OPERATOR_MSGS, 0.005 * n):
                continue
            runs: list[list[int]] = []
            for t, _ in h:
                if runs and t - runs[-1][1] <= 2 * NS:
                    runs[-1][1] = t
                else:
                    runs.append([t, t])
            text = f"{src} for {len(h) / n:.1%} (first at {fmt_rel(h[0][0], start)}, last at {fmt_rel(h[-1][0], start)}"
            if len(h) < 0.5 * n:  # somebody who takes over now and then: say when
                longest = sorted(sorted(runs, key=lambda x: x[0] - x[1])[:5])
                text += f"; {len(runs)} stretch(es), " + ("the longest " if len(runs) > 5 else "") + ", ".join(f"{fmt_rel(a, start)}-{fmt_rel(b, start)}" for a, b in longest)
            parts.append(text + ")")
        if parts:
            F.append(Finding("COMMAND_SOURCES", "L2", "info", f"{tr.sink} repeated the commands of {', '.join(parts)} of its movement: whose topics these are is not something the log says. Ask, or give an account of who was driving when (--claims) to hold against it"))

    wheels: dict[str, list] = {}  # measured speeds, in the order of a command's numbers
    for m in log.messages:
        if m.motion and not unseen(m):
            wheels.setdefault(m.topic, []).append((T(m), (0.0, 0.0, m.motion[3], m.motion[1], m.motion[2], 0.0)))
    wheels = {k: sorted(v) for k, v in wheels.items()}

    def doubt(kind: str, topic: str, stick: str, cuts, other: str = "") -> None:
        why = f"{tr.sink} has numbers of its own kind, so it can't be compared with the stick's commands" if tr.told and tr.sink in log.own_commands else "that is the topic the motors seem to follow. The robot may have ignored the stick, or changed its commands much on the way" if other and other == tr.sink else f"{tr.sink}, which repeats the others, repeated that one" if tr.sink and known(tr) else "the log doesn't show which of the two the motors followed"
        words = DOUBT[kind].format(topic=topic, stick=stick, other=other, why=why)
        r.doubts += [Doubt(a, b, kind, topic, stick, words) for a, b, *_ in cuts if not any(d.topic == topic and d.t_start <= b and a <= d.t_end for d in r.doubts)]

    def sure(topic: str, stick: str, cuts) -> list:
        """the cuts in which this stick really was driving, as far as the log shows; the others become doubts"""
        if not cuts:
            return []
        if stick and only_speed(sticks[stick], tr.all.get(topic, [])):
            doubt("speed", topic, stick, cuts)
            return []
        if stick and stick not in person and no_joystick(log.messages, stick):
            doubt("program", topic, stick, cuts)
            return []
        kept, loose = heeded(tr, topic, cuts, wheels.values())
        for a, b, other in loose if not tr.told or tr.sink in log.own_commands else ():  # known not to have reached the motors: no driving, and nothing to doubt
            doubt("another" if stick else "unseen", topic, stick, [(a, b)], other)
        return kept

    def tell_doubts() -> None:
        for words in dict.fromkeys(d.words for d in r.doubts):
            cuts = merge([(d.t_start, d.t_end) for d in r.doubts if d.words == words])
            F.append(Finding("DRIVER_UNCLEAR", "L2", "info", f"between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b in cuts[:8])}{f' and in {len(cuts) - 8} more stretches' if len(cuts) > 8 else ''}, {words}. So this says neither that a person drove nor that nobody did", cuts[0][0], cuts[-1][1]))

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
        r.moving = moving_runs(tr)
        joints = arm_rows(log.messages, T, unseen)
        r.arms = arm_commands(joints)
        r.wheels = any(any(abs(x) > 1e-9 for x in c) for v in tr.all.values() for _, c in v)
        r.planned = planned_arms(joints, r.arms)
        for p in r.planned:
            F.append(Finding("PLANNED_STEPS", "L2", "info", planned_words(p)))
        for h in held_arms(joints, start, end):
            cuts = arm_spans(h["seconds"], start, end)
            if not cuts:
                continue
            r.driven += [(a, b, h["commands"] or h["robot"], "arm", h["arm"]) for a, b in cuts]
            if not r.wheels:
                r.moving = merge(r.moving + arm_spans(h["moving"], start, end))
            F.append(Finding("ARM_FOLLOWED", "L2", "info", f"{held_words(h)}. That was so between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b in cuts[:12])}{f' and in {len(cuts) - 12} more stretches' if len(cuts) > 12 else ''}: whoever moved that arm was driving then"))
        name_sources(tr)
        for topic, stick in sticks.items():
            hit = follow_stick(stick, tr, [(start, end)])
            taps = fed(stick, tr, [(start, end)])
            if taps:
                taps = (*taps[:3], sure(taps[0], topic, taps[3]))
                r.driven += [(a, b, taps[0], "stick", topic) for a, b, _ in taps[3]]
                if taps[3]:
                    F.append(Finding("STICK_FEEDS", "L2", "info", f"{fed_words(topic, taps)}. Its commands moved the robot between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b, _ in taps[3][:12])}{f' and in {len(taps[3]) - 12} more stretches' if len(taps[3]) > 12 else ''}: whoever held that stick was driving then"))
            else:
                push = pushed(stick, tr, [(start, end)])
                if push:
                    push = (*push[:2], sure(push[0], topic, push[2]))
                    r.driven += [(a, b, push[0], "stick", topic) for a, b, _ in push[2]]
                    if push[2]:
                        F.append(Finding("STICK_FEEDS", "L2", "info", f"{push_words(topic, push)}. Its commands moved the robot between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b, _ in push[2][:12])}{f' and in {len(push[2]) - 12} more stretches' if len(push[2]) > 12 else ''}: whoever held that stick was driving then"))
                elif mix := blended(stick, tr, [(start, end)]):
                    r.driven += [(a, b, mix[0], "shared", topic) for a, b, _ in mix[3]]
                    F.append(Finding("STICK_BLENDED", "L2", "info", f"{blend_words(topic, mix)}. Shared control between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b, _ in mix[3][:12])}{f' and in {len(mix[3]) - 12} more stretches' if len(mix[3]) > 12 else ''}"))
                elif not hit and (same := repeats(stick, tr)):
                    F.append(Finding("STICK_REPEATS", "L2", "info", repeat_words(topic, same)))
            if not hit:
                timed = stick_timed(stick, tr, [(start, end)])
                if timed:
                    timed = (*timed[:3], sure(timed[0], topic, timed[3]))
                if timed and timed[3]:
                    r.driven += [(a, b, timed[0], "stick", topic) for a, b, _ in timed[3]]
                    F.append(Finding("STICK_TIMED", "L2", "info", f"the commands on {timed[0]} were made by the joystick on {topic} between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b, _ in timed[3][:8])}: their changes came within 2 ms after a stick message ({timed[1]:.0%}, against {timed[2]:.0%} when moved by a few ms). Whoever held that stick was driving then"))
            if hit:
                hit = (hit[0], sure(hit[0], topic, hit[1]))
            if hit and hit[1]:
                verdict, via, share, chance = stick_timing(stick, tr, hit[1])
                how = {"caused": f": whoever held that stick was driving then (the commands on {via} came within 2 ms of its messages, {share:.0%} against {chance:.0%} when moved by a few ms)",
                       "not shown": ": probably whoever held that stick was driving then; the commands' timing does not confirm it (a teleop node on its own timer, or somebody copying the robot)"}.get(verdict, ": whoever held that stick was driving then")
                r.driven += [(a, b, hit[0], "stick", topic) for a, b in hit[1]]
                F.append(Finding("STICK_FOLLOWED", "L2", "info", f"{hit[0]} followed the joystick on {topic} between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b in hit[1][:8])}{how}"))
        if not any(f.code in ("STICK_FEEDS", "STICK_BLENDED", "STICK_TIMED", "STICK_FOLLOWED") for f in F):
            for topic, (steps, cuts) in grid_stretches(tr, [(start, end)]).items():
                if topic in software:
                    continue  # somebody who knows the robot says that no hand is behind them
                if steps[3:] == ONE_GRID and topic not in person:
                    doubt("steps", topic, "", cuts)
                    continue
                cuts = sure(topic, "", cuts)
                if not cuts:
                    continue
                r.driven += [(a, b, topic, "steps", "") for a, b, _ in cuts]
                F.append(Finding("STICK_STEPS", "L2", "info", f"{step_words(topic, steps)}. No recorded joystick was matched to them, so probably a person was driving with one that is not in this log. They moved the robot between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b, _ in cuts[:12])}{f' and in {len(cuts) - 12} more stretches' if len(cuts) > 12 else ''}"))
        for topic in sorted(person & set(tr.all)):  # said to be a person's alone: its commands that moved the robot were a person's
            times = [t for t, c in tr.all[topic] if any(abs(x) > 1e-3 for x in c)]
            cuts = [(a, b) for a, b in merge([(t, t + NS) for t in times]) if len(times) >= MIN_DISTINCT_OPERATOR_MSGS]
            cuts = [(a, max(a, b - NS)) for a, b in cuts]
            cuts = [c for c in sure(topic, "", cuts) if not any(x <= c[1] and c[0] <= y for x, y, *_ in r.driven)]
            if cuts:
                r.driven += [(a, b, topic, "told", "") for a, b in cuts]
                F.append(Finding("PERSON_TOPIC", "L2", "info", f"{topic} moved the robot between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b in cuts[:12])}{f' and in {len(cuts) - 12} more stretches' if len(cuts) > 12 else ''}, and the setup file says that only a person steers with it"))
        moved = {t: cuts for t, s in sticks.items() if (cuts := stick_moved(s))}
        if r.wheels and not r.driven and not r.doubts and not tr.told and not any(f.code == "STICK_REPEATS" for f in F):  # somebody held a stick while the robot drove, and nothing shows what it did
            r.doubts += [Doubt(a, b, "unmatched", "", t, DOUBT["unmatched"].format(stick=t)) for t, cuts in moved.items() if sum(b - a for a, b in cuts) >= 2 * NS for a, b in cuts]
        tell_doubts()
        if moved and not r.wheels and not r.driven:  # no drive command anybody knows: do the robot's own messages carry the stick?
            own = motor_topics(log.messages, T, unseen)
            for topic in sorted(moved):
                hits = follows_stick(sticks[topic], own)
                real = [h for h in hits if not h["plain"]]
                for h in real:
                    r.wheels = True
                    r.driven += [(a, b, h["topic"], "stick", topic) for a, b, _ in h["spans"]]
                    more = f" and in {len(h['spans']) - 12} more stretches" if len(h["spans"]) > 12 else ""
                    F.append(Finding("STICK_MOTORS", "L2", "info", f"{h['topic']} is made by the joystick on {topic}: a number in it is {'a mix of two axes' if h['mixed'] else 'one axis'} of the stick in {h['share']:.0%} of comparisons ({h['moved']:.0%} with the stick moved in time). That was so between {', '.join(f'{fmt_rel(a, start)} and {fmt_rel(b, start)}' for a, b, _ in h['spans'][:12])}{more}. If those numbers go to the motors, whoever held that stick was driving then"))
                if not real:
                    r.stick_loose += [(a, b, topic) for a, b in moved[topic]]
                    if hits:
                        F.append(Finding("STICK_COPIED", "L2", "info", f"{', '.join(h['topic'] for h in hits)} repeats the joystick on {topic}. It may command the motors, or be a second copy of the joystick: ask"))
        return r
    def timeline() -> list[Segment]:
        reports.sort(key=lambda x: x[0])

        # What counts as "the robot was still running"? Any message that isn't the recorder's own.
        activity = sorted(T(m) for m in log.messages if m.topic not in QUAILL_TOPICS)

        # Heartbeat: how often does this recorder repeat the control state?
        if len(reports) >= 3:
            gaps = [b[0] - a[0] for a, b in zip(reports, reports[1:]) if b[0] > a[0]]
            r.heartbeat_ns = int(statistics.median(gaps)) if gaps else None
        threshold = max(3 * r.heartbeat_ns, 5 * NS) if r.heartbeat_ns else FEW_REPORTS_NS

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
    r.moving = moving_runs(tr)
    slack = CLAIM_SLACK_NS if r.from_claims else 0  # people round their times

    # The recorder can lie by omission: a human drives through a channel the mode flag does not watch.
    # Human command traffic during a stretch reported as not-human is the visible trace of that.
    if r.operator_topics:
        theirs = [m for m in log.messages if m.topic in r.operator_topics and not unseen(m) and not _is_word(m)]
        hands = _touched(theirs)
        op = sorted((T(m), content_key(m)) for m in theirs if id(m) in hands or -id(m) not in hands)
        if r.from_claims:  # an account from outside is contradicted by commands the motors followed, not by a stick somebody touched
            op = sorted(h for t in r.operator_topics for h in tr.hits.get(t, []))
        unseen_ops = sum(1 for m in log.messages if m.topic in r.operator_topics and unseen(m))
        op_times = [t for t, _ in op]
        drives = {t: v for t, v in tr.all.items() if any(abs(x) > 1e-3 for _, c in v for x in c)}
        only_name = drives and not set(drives) & person and not set(drives) - set(r.operator_topics) and len(drives) == 1 and not any(s.who == "human" for s in segs)

        def followed(cuts: list[list[int]]) -> list[list[int]]:
            """without those in which only a name speaks for a person, or the motors followed something else"""
            kept = []
            for a, b in cuts:
                mine = [t for t in drives if t in r.operator_topics and any(a <= x <= b and any(abs(y) > 1e-3 for y in c) for x, c in drives[t])]
                if only_name and mine and not any(a <= T(m) <= b for m in theirs if id(m) in hands):
                    doubt("name", mine[0], "", [(a, b)])
                    continue
                if not mine:
                    kept.append([a, b])
                    continue
                stick, rest = ", ".join(t for t in r.operator_topics if t not in drives), []
                for t in mine:  # only while it asked for movement: a topic that also says "stop" all day would drown a short drive in the planner's
                    good, bad = heeded(tr, t, _pushes([x for x, c in drives[t] if a <= x <= b and any(abs(y) > 1e-3 for y in c)]), wheels.values())
                    kept += [[x, y] for x, y in good]
                    rest += [(x, y, t, other) for x, y, other in bad]
                for x, y, t, other in rest if not tr.told else ():
                    if not any(p <= y and x <= q for p, q in kept):
                        doubt("another" if stick else "named", t, stick, [(x, y)], other)
            return [[x, y] for x, y in merge([tuple(c) for c in kept])]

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
                cuts: list[list[int]] = []
                for t in op_times[i:j]:
                    if cuts and t - cuts[-1][1] <= 2 * NS:
                        cuts[-1][1] = t
                    else:
                        cuts.append([t, t])
                if not r.from_claims:
                    cuts = followed(cuts)
                    if not cuts:
                        continue
                    part = [h for t, h in op[i:j] if any(a <= t <= b for a, b in cuts)]
                    if len(set(part)) < MIN_DISTINCT_OPERATOR_MSGS:
                        continue
                    i, j, distinct = bisect.bisect_left(op_times, cuts[0][0]), bisect.bisect_right(op_times, cuts[-1][1]), len(set(part))
                r.operator_cuts += [(a, b) for a, b in cuts]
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
    for topic, stick in sticks.items() if other else ():
        if topic in r.operator_topics:
            continue  # looked at above
        hit = follow_stick(stick, tr, other)
        timed = None if hit else stick_timed(stick, tr, other)
        if hit:
            hit = (hit[0], sure(hit[0], topic, hit[1]))
        elif timed:
            timed = (*timed[:3], sure(timed[0], topic, timed[3]))
        seen = list(hit[1]) if hit else [(a, b) for a, b, _ in timed[3]] if timed else []
        taps = fed(stick, tr, other)
        if taps:
            taps = (*taps[:3], sure(taps[0], topic, taps[3]))
        for a, b, n in taps[3] if taps else ():
            if any(x <= b and a <= y for x, y in seen):
                continue  # already reported by a check below
            F.append(
                Finding(
                    "CONTROL_SUSPECT",
                    "L2",
                    "warn",
                    f"between {fmt_rel(a, start)} and {fmt_rel(b, start)}, while control was reported as not human, {n} moving commands came from {taps[0]}. {fed_words(topic, taps)}. Somebody holding that stick was driving, or software was publishing joystick messages. Look at this stretch",
                    a,
                    b,
                )
            )
        push = None if taps else pushed(stick, tr, other)
        if push:
            push = (*push[:2], sure(push[0], topic, push[2]))
        for a, b, n in push[2] if push else ():
            if any(x <= b and a <= y for x, y in seen):
                continue
            F.append(
                Finding(
                    "CONTROL_SUSPECT",
                    "L2",
                    "warn",
                    f"between {fmt_rel(a, start)} and {fmt_rel(b, start)}, while control was reported as not human, {n} moving commands came from {push[0]}. {push_words(topic, push)}. Somebody holding that stick was driving, or software was publishing joystick messages. Look at this stretch",
                    a,
                    b,
                )
            )
        mix = None if taps or push else blended(stick, tr, other)
        for a, b, n in mix[3] if mix else ():
            if any(x <= b and a <= y for x, y in seen):
                continue
            F.append(
                Finding(
                    "CONTROL_SUSPECT",
                    "L2",
                    "warn",
                    f"between {fmt_rel(a, start)} and {fmt_rel(b, start)}, while control was reported as not human, {blend_words(topic, mix)} ({n} commands). Somebody was steering together with the robot, or software was publishing joystick messages. Look at this stretch",
                    a,
                    b,
                )
            )
        if not (hit or timed or taps or push or mix) and (same := repeats(stick, tr)):
            F.append(Finding("STICK_REPEATS", "L2", "info", repeat_words(topic, same)))
        if not hit:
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
        if not hit[1]:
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
    for h in held_arms(arm_rows(log.messages, T, unseen), start, end) if other else ():
        for a, b in arm_spans(h["seconds"], start, end):
            for x, y in other:
                a1, b1 = max(a, x + EDGE_NS), min(b, y - EDGE_NS)
                if b1 - a1 >= 2 * NS:
                    F.append(Finding("CONTROL_SUSPECT", "L2", "warn", f"between {fmt_rel(a1, start)} and {fmt_rel(b1, start)}, while control was reported as not human, {held_words(h)}. Somebody was probably moving that arm", a1, b1))
    told = [(f.t_start, f.t_end) for f in F if f.code in ("CONTROL_SUSPECT", "CONTROL_INCONSISTENT") and f.t_start is not None and f.t_end is not None]
    for topic, (steps, cuts) in grid_stretches(tr, other).items() if other else ():
        if topic in r.operator_topics:
            continue
        if topic in software:
            continue
        if steps[3:] == ONE_GRID:
            doubt("steps", topic, "", cuts)
            continue
        for a, b, n in sure(topic, "", cuts):
            if any(x <= b and a <= y for x, y in told):
                continue
            F.append(
                Finding(
                    "CONTROL_SUSPECT",
                    "L2",
                    "warn",
                    f"between {fmt_rel(a, start)} and {fmt_rel(b, start)}, while control was reported as not human, {n} moving commands came from {topic}, and {step_words(topic, steps)}. No joystick message in this log explains them: either somebody drove with a joystick that was not recorded, or this robot's own software picks its speeds from such a list. Look at this stretch",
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

    drives_at_all = any(abs(x) > 1e-9 for v in tr.all.values() for _, c in v for x in c)
    if other and drives_at_all and not tr.told and not r.doubts and not any(f.code in ("CONTROL_SUSPECT", "CONTROL_INCONSISTENT", "STICK_REPEATS") for f in F):
        for topic, stick in sticks.items():  # a stick was moved while the reports said software, and nothing shows what it did. One that is matched elsewhere was ignored here
            cuts = [(max(a, x), min(b, y)) for a, b in stick_moved(stick) for x, y in ((x + EDGE_NS, y - EDGE_NS) for x, y in other) if min(b, y) - max(a, x) > 0]
            if topic in r.operator_topics or sum(b - a for a, b in cuts) < 2 * NS or fed(stick, tr, [(start, end)]) or pushed(stick, tr, [(start, end)]) or blended(stick, tr, [(start, end)]):
                continue
            r.doubts += [Doubt(a, b, "unmatched", "", topic, DOUBT["unmatched"].format(stick=topic)) for a, b in cuts]

    by_hand = lambda t: any(a <= t <= b for a, b in human)  # noqa: E731
    r.seconded = bool(r.traced_operator_topics) or any(len({a for t, a in s if by_hand(t)}) >= MIN_DISTINCT_OPERATOR_MSGS for s in sticks.values()) or any(len({c for t, c in tr.all.get(k, []) if by_hand(t)}) >= MIN_DISTINCT_OPERATOR_MSGS for k in r.operator_topics)
    tell_doubts()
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
