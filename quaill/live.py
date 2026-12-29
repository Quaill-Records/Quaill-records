"""The joystick checks while the robot runs: "this says autonomous, but a joystick is making the commands".

LiveWatch only listens. It never sends a command, never stops a robot, and is not a safety function. It has seen less
than the finished log holds, so it says "look at this"; `quaill verify` on the finished log stays the answer.

    w = LiveWatch()
    w.add(time_ns, topic, encoding, type_name, data)     # every message, as it arrives; anything that is no command is dropped
    for alert in w.look(now_ns): ...                       # about every 2 s

Which topic a joystick feeds takes a while to learn from ordinary taps. It is learned once and kept: push the stick
around for about 20 s when the watcher is installed, store `w.known`, and give it back with LiveWatch(known=...).

Memory: the last `keep_s` seconds of motion commands and joystick states, nothing else.
"""
from __future__ import annotations

import bisect
from collections import deque
from dataclasses import dataclass

from .checks.heeded import _instead, alike, goes_with, heeded, known, only_speed
from .checks.stick import _axes, follow_stick, stick_timed
from .checks.stickfed import MIN_TAP, _off_rest, _pure, fed, fed_stretches
from .checks.stickgrid import ONE_GRID, grid_stretches
from .checks.stickpush import pushed as push_rule
from .checks.trace import Trace, _matches, command_vector, may_be_command, trace_vectors
from .findings import NS
from .mcapio import CONTROL_TOPIC, HUMAN_MODES, Msg

LOOK_BACK_NS = 6 * NS
MIN_USUAL = 100  # commands before a topic counts as the usual one
STEPS_WHY = "its speeds are evenly spaced like the positions of a gamepad's stick: probably a person with a stick this watcher cannot see"
COMPARE_NS = 10 * NS  # what the motors were sent is held against the stick's commands over at least this long
QUIET_NS = 5 * NS  # taps closer together than this are one alert
CLOCK_BACK_NS = NS // 2  # a clock that steps back further than this was set: what was seen before can't be placed any more


@dataclass
class Alert:
    said: int  # when it could first be said, ns
    start: int
    end: int
    stick: str
    commands: str
    why: str
    kind: str = "stick"  # "stick": a joystick makes the commands. "unclear": it does, or something looks like it, and there is another explanation, named in why. "source": the motors follow another topic than usual, whoever that is


class LiveWatch:
    def __init__(self, keep_s: float = 600, assume_autonomous: bool = True, known: dict[str, str] | None = None, learn_s: float = 10, usual: str | None = None):
        """assume_autonomous: with no control reports in sight, treat the robot as one that claims to drive itself. usual: the topic of the robot's own planner, if known"""
        self.keep, self.learn_every = int(keep_s * NS), int(learn_s * NS)
        self.assume = assume_autonomous
        self.sticks: dict[str, deque] = {}  # topic -> (time, axes)
        self.commands: dict[str, deque] = {}  # topic -> (time, numbers)
        self.modes: deque[tuple[int, bool]] = deque()  # (time, a human is reported in control)
        self.known = dict(known or {})  # joystick topic -> the command topic it feeds
        self.given = set(self.known)  # told at installation: kept. Learned ones are looked at again each time
        self.sink: str | None = None
        self.usual_given = usual is not None
        self.usual = usual  # the topic the motors mostly repeat
        self.rare: set[str] = set()
        self.buttons: set[str] = set()  # joystick topics that showed a button; a program's own numbers have none
        self.stepped: set[str] = set()  # topics whose numbers sit on the steps of a stick, no joystick seen for them
        self.learned = self.pushed = -(1 << 62)  # last full look; last time a stick was off its rest position
        self.told: dict[str, list[list[int]]] = {}  # joystick topic -> stretches already reported
        self.newest = -(1 << 62)

    def _clock(self, t: int) -> int:
        """t, never earlier than what came before. A clock that was set back (a robot that gets the time from the network) starts the watch anew:
        only what was learned and who was last reported in control are kept"""
        if t < self.newest - CLOCK_BACK_NS:
            self.sticks.clear()
            self.commands.clear()
            self.told.clear()
            self.modes = deque([(t, self.modes[-1][1])] if self.modes else [])
            self.learned = self.pushed = -(1 << 62)
            self.newest = t
        self.newest = max(self.newest, t)
        return self.newest

    def add(self, t: int, topic: str, encoding: str, type_name: str | None, data: bytes, schema_encoding: str | None = None, schema_data: bytes | None = None) -> None:
        if topic != CONTROL_TOPIC and (topic.startswith("/quaill/") or not (may_be_command(encoding, type_name, data) or (type_name or "").rsplit("/", 1)[-1] == "Joy")):
            return
        t = self._clock(t)
        m = Msg(topic=topic, log_time=t, publish_time=t, sequence=0, hash="", data=data, encoding=encoding, schema_name=type_name, schema_encoding=schema_encoding, schema_data=schema_data)
        if topic == CONTROL_TOPIC:
            b = m.body()
            if isinstance(b, dict) and isinstance(b.get("mode"), int):
                human = b["mode"] in HUMAN_MODES
                if not self.modes or self.modes[-1][1] != human:
                    self.modes.append((t, human))
        elif (type_name or "").rsplit("/", 1)[-1] == "Joy":
            a = _axes(m)
            if a is not None:
                if topic not in self.buttons and isinstance(b := m.body(), dict) and b.get("buttons"):
                    self.buttons.add(topic)
                q = self.sticks.setdefault(topic, deque())
                if q and q[-1][1] != a:
                    self.pushed = t
                q.append((t, a))
        else:
            v = command_vector(m.body())
            if v is not None:
                self.commands.setdefault(topic, deque()).append((t, v))

    def _not_human(self, now: int) -> list[tuple[int, int]]:
        begin = now - self.keep
        if not self.modes:
            return [(begin, now)] if self.assume else []
        out = [(begin, self.modes[0][0])] if self.assume and self.modes[0][0] > begin else []
        for (t, human), nxt in zip(self.modes, [x[0] for x in list(self.modes)[1:]] + [now]):
            if not human and nxt > begin:
                out.append((max(t, begin), nxt))
        return out

    def _recent(self, since: int) -> dict[str, list]:
        out = {}
        for topic, q in self.commands.items():
            part = []
            for x in reversed(q):
                if x[0] < since:
                    break
                part.append(x)
            if part:
                out[topic] = part[::-1]
        return out

    def look(self, now: int) -> list[Alert]:
        now = self._clock(now)
        for q in (*self.sticks.values(), *self.commands.values()):
            while q and q[0][0] < now - self.keep:
                q.popleft()
        while len(self.modes) > 1 and self.modes[1][0] < now - self.keep:
            self.modes.popleft()
        spans = self._not_human(now)
        found: dict[str, list] = {}
        if not spans or not self.commands:
            return []
        if now - self.learned >= (self.learn_every if (pushed := self.pushed > self.learned) else 6 * self.learn_every) or (self.sink is None and now - self.learned >= NS and len(self.commands) > 1):
            self._learn(now, spans, found, pushed)
        # Quick look: only topics a joystick is known to feed, only the last seconds.
        near = [(max(a, now - LOOK_BACK_NS), b) for a, b in spans if b > now - LOOK_BACK_NS]
        if self.known and near:
            recent = self._recent(now - LOOK_BACK_NS - NS)
            for topic, cmd in self.known.items():
                if cmd not in recent:
                    continue
                hits = {cmd: _matches(moving(recent[cmd]), moving(recent[self.sink]))} if self.sink and self.sink != cmd and self.sink in recent else {}
                if self.sink and self.sink != cmd and not hits.get(cmd):
                    continue  # the robot did not follow it
                stick = [x for x in self.sticks.get(topic, ()) if x[0] >= now - LOOK_BACK_NS - 3 * NS]
                times = [x for x, _ in stick]
                tr = Trace(self.sink, hits, [], recent)
                mine = [(t, c) for t, c in hits.get(cmd) or moving(recent[cmd]) if stick and _off_rest(stick, times, t)]
                for a, b, _ in fed_stretches(tr, cmd, near, mine, different=1):
                    found.setdefault(topic, []).append((a, b, cmd, "commands from the topic this joystick feeds"))
        if self.stepped and near:
            recent = self._recent(now - LOOK_BACK_NS - NS)
            for cmd in self.stepped & set(recent):
                mine = moving(recent[cmd]) if self.sink in (None, cmd) else _matches(moving(recent[cmd]), moving(recent.get(self.sink, [])))
                for a, b, _ in fed_stretches(Trace(self.sink, {cmd: mine} if self.sink != cmd else {}, [], recent), cmd, near, mine, different=1):
                    found.setdefault("steps " + cmd, []).append((a, b, cmd, STEPS_WHY))
        sources = self._other_source(now, near) if near and self.sink and self.usual else []
        out = []
        for topic, rows in found.items():
            told = self.told.setdefault(topic, [])
            for a, b, cmd, why in sorted(rows):
                if topic.startswith("steps ") and any(a <= x[1] + QUIET_NS and b >= x[0] - QUIET_NS for k, v in self.told.items() if k != topic for x in v):
                    continue  # already told, by its own joystick or as another source
                same = next((x for x in told if a <= x[1] + QUIET_NS and b >= x[0] - QUIET_NS), None)
                if same:
                    same[0], same[1] = min(same[0], a), max(same[1], b)
                else:
                    kind, why = ("stick", why) if topic.startswith("steps ") else self._heeded(topic, cmd, a, b, why, now)
                    if not kind:
                        continue
                    told.append([a, b])
                    out.append(Alert(now, a, b, "" if topic.startswith("steps ") else topic, cmd, why, kind))
            self.told[topic] = [x for x in told if x[1] > now - 2 * self.keep]
        for a, b, src in sources:
            told = self.told.setdefault("source " + src, [])
            if any(a <= x[1] + QUIET_NS and b >= x[0] - QUIET_NS for k, v in self.told.items() if k != "source " + src for x in v):
                continue  # a stick was already named for it
            if told and a <= told[-1][1] + QUIET_NS:
                told[-1][1] = max(told[-1][1], b)
            else:
                told.append([a, b])
                out.append(Alert(now, a, b, "", src, f"{self.sink} follows {src} instead of {self.usual}, which it mostly follows: a person or another program took over", "source"))
        return out

    def _heeded(self, topic: str, cmd: str, a: int, b: int, why: str, now: int) -> tuple[str, str]:
        """(kind of alert, why), or ("", "") when the motors are known to have followed something else: then nobody was driving with that stick"""
        first = min((q[0][0] for q in self.commands.values() if q), default=b)
        if now - first < COMPARE_NS // 2 and len(self.commands) > 1:
            self.pushed = max(self.pushed, now)  # too early to say what the motors follow; the next full look comes back to it
            return "", ""
        began, a = a, min(a, b - COMPARE_NS)  # a short push has no shape of its own to compare
        near = {}
        for k, q in self.commands.items():
            rows = []
            for x in reversed(q):
                if x[0] < a - NS:
                    break
                if x[0] <= b + NS:
                    rows.append(x)
            if rows:
                near[k] = rows[::-1]
        tr = trace_vectors(near)
        if known(tr) and tr.sink:
            # the motors repeated another topic. That can still be this stick, smoothed on the way, but ten seconds of two drives agree by
            # chance now and then, so here both axes have to go together closely. What is passed over, the finished log's check still sees
            other, loose = _instead(tr, cmd, a, b), []
            if other and not _passed_on(tr, cmd, began, b) and alike(tr.all.get(cmd, []), tr.all[tr.sink], [(a, b)], True) < 0.9:
                if other != tr.sink:
                    return "", ""
                if not goes_with(tr, cmd, tr.all[tr.sink], [(began, b)]):  # its numbers are nobody's: smoothed on the way
                    return "unclear", f"{why}. But the commands on {other}, which the motors seem to follow, don't go with them: the robot may have ignored the stick, or changed its commands much on the way"
        else:
            _, loose = heeded(tr, cmd, [(a, b)])
        if loose:
            return "unclear", f"{why}. But {loose[0][2]} sent different commands at the same time, and it isn't known which of the two the motors followed"
        stick = list(self.sticks.get(topic, ()))
        if len(stick) >= 50 and topic not in self.buttons:
            return "unclear", f"{why}. But {topic} never showed a button: a program's own numbers can look like that"
        if only_speed(stick, moving(self.commands.get(cmd, ()))):
            return "unclear", f"{why}. But it is one trigger, and the commands also turn both ways: a person may only have limited the speed"
        return "stick", why

    def _other_source(self, now: int, near) -> list[tuple[int, int, str]]:
        """Stretches of the last seconds in which the motors repeated a topic they rarely repeat, and not their usual one."""
        recent = self._recent(now - LOOK_BACK_NS - NS)
        if self.sink not in recent:
            return []
        dst = moving(recent[self.sink])
        usual = {t for t, _ in _matches(moving(recent.get(self.usual, [])), dst)}
        out = []
        for src, cmds in recent.items():
            if src in (self.sink, self.usual) or not (self.usual_given or src in self.rare):
                continue
            sent = moving(cmds)
            hits = _matches(sent, dst)
            if self.usual_given and not moving(recent.get(self.usual, [])):  # the planner is silent: a limiter may have changed the numbers on the way
                times = [t for t, _ in sent]
                hits = [(t, c) for t, c in dst if (i := bisect.bisect_right(times, t)) and t - times[i - 1] <= NS // 10]
            hits = [(t, c) for t, c in hits if t not in usual and any(a <= t <= b for a, b in near)]
            if len(hits) >= 5 and len({c for _, c in hits}) >= (1 if self.usual_given else 2):  # a stick held at its stop sends one number
                out.append((hits[0][0], hits[-1][0], src))
        return out

    def _learn(self, now: int, spans, found: dict[str, list], pushed: bool) -> None:
        """The checks of a finished log, on the window. Costs more, so only every learn_s and only after a stick moved."""
        self.learned = now
        tr = trace_vectors({k: list(q) for k, q in self.commands.items() if q})
        self.sink = tr.sink or self.sink
        n = {k: len(v) for k, v in tr.hits.items()}
        if n and not self.usual_given:
            top = max(n, key=lambda k: (n[k], k))
            self.usual = top if n[top] >= MIN_USUAL else None
            self.rare = {k for k in tr.all if k != top and n.get(k, 0) < 0.3 * n[top]}
        for topic, q in self.sticks.items():
            stick = list(q)
            if not stick or not pushed:
                continue
            rows = found.setdefault(topic, [])
            f = fed(stick, tr, spans)
            times = [x for x, _ in stick]
            if topic not in self.given and topic in self.known and self.known[topic] in tr.all and not _pure(stick, times, tr.all[self.known[topic]]):
                del self.known[topic]  # it looked like the stick's own topic while only the stick had been used
            if f:
                if _pure(stick, times, tr.all[f[0]]) and topic not in self.given:
                    self.known[topic] = f[0]
                rows += [(a, b, f[0], "the same stick position gives the same command, every time") for a, b, _ in f[3]]
            else:
                p = push_rule(stick, tr, spans)
                if p:
                    if topic not in self.given:
                        self.known[topic] = p[0]
                    rows += [(a, b, p[0], "the commands start when the stick is pushed, in its direction, and never without it") for a, b, _ in p[2]]
            t = stick_timed(stick, tr, spans)
            if t:
                rows += [(a, b, t[0], "the commands come within 2 ms after the stick moves") for a, b, _ in t[3]]
            if not rows:
                h = follow_stick(stick, tr, spans)
                if h:
                    rows += [(a, b, h[0], "the commands follow the stick for 10 s and more") for a, b in h[1]]
        owned = {cmd for rows in found.values() for _, _, cmd, _ in rows} | set(self.known.values())
        self.stepped = set()
        for cmd, (steps, cuts) in grid_stretches(tr, spans).items():
            if cmd not in owned and steps[3:] != ONE_GRID:  # evenly spaced through both directions: a policy that picks from a list looks the same
                self.stepped.add(cmd)
                found.setdefault("steps " + cmd, []).extend((a, b, cmd, STEPS_WHY) for a, b, _ in cuts)


def _passed_on(tr: Trace, cmd: str, a: int, b: int) -> bool:
    """in a push too short to weigh much in ten seconds: did the motors get this topic's numbers, and nobody else's?"""
    sent = [t for t in tr.moving if a <= t <= b]
    others = {t for k, h in tr.hits.items() if k != cmd for t, _ in h}
    mine = sum(a <= t <= b and t not in others for t, _ in tr.hits.get(cmd, ()))
    return mine >= max(MIN_TAP, len(sent) / 2)


def moving(cmds):
    return [(t, v) for t, v in cmds if any(abs(x) > 1e-3 for x in v)]


def replay(log, every_s: float = 2.0, keep_s: float = 600, known: dict[str, str] | None = None, usual: str | None = None):
    """Feed a finished log as if it were happening. Yields alerts in the order a live watcher would have raised them."""
    w = LiveWatch(keep_s, known=known, usual=usual)
    nxt = None
    for m in log.messages:
        if nxt is None:
            nxt = m.log_time + int(every_s * NS)
        while m.log_time >= nxt:
            yield from w.look(nxt)
            nxt += int(every_s * NS)
        if m.data is not None:
            w.add(m.log_time, m.topic, m.encoding, m.schema_name, m.data, m.schema_encoding, m.schema_data)
    if nxt is not None:
        yield from w.look(log.end)
