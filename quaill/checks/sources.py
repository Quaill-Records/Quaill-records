"""Which programs could send commands to the robot, from the list the quaill_sources node wrote into the log.

This shows a second program that was connected to the controls, whatever drove it: a joystick, a VR headset, a phone. It
doesn't show what a program did inside, a program chooses its own name, and commands that don't go through ROS are not seen."""
from __future__ import annotations

import json
from dataclasses import dataclass, field

from ..findings import Finding, fmt_rel

SOURCES_TOPIC = "/quaill/sources"
NS = 1_000_000_000
MOST_S = 60.0  # a list that promises to come less often than this is not believed
LATE = 3  # lists that may be missed in a row before the time counts as not watched


@dataclass
class Program:
    name: str
    topic: str
    cuts: list[tuple[int, int]] = field(default_factory=list)  # when it was connected


@dataclass
class SourcesResult:
    present: bool = False
    programs: list[Program] = field(default_factory=list)
    unwatched: list[tuple[int, int]] = field(default_factory=list)
    findings: list[Finding] = field(default_factory=list)

    def came(self, start: int) -> list[tuple[int, Program]]:
        """programs that were not there from the start"""
        first = min((a for a, _ in (c for p in self.programs for c in p.cuts)), default=start)
        return sorted(((a, p) for p in self.programs for a, _ in p.cuts if a > first), key=lambda x: x[0])


def _read(m) -> tuple[float, dict[str, list[str]]] | None:
    b = m.body()
    try:
        d = json.loads(b["data"]) if isinstance(b, dict) and isinstance(b.get("data"), str) else b
        return min(max(float(d["every_s"]), 0.1), MOST_S), {str(t): sorted({str(p) for p in ([x["from"]] if isinstance(x["from"], str) else x["from"])}) for t, x in d["topics"].items()}
    except Exception:
        return None


def check_sources(log, time_of, unlinked=frozenset()) -> SourcesResult:
    """unlinked: id() of messages that a running chain never saw. Such a list may have been added later, so it says nothing"""
    r = SourcesResult()
    said = sorted(((time_of(m), m) for m in log.messages if m.topic == SOURCES_TOPIC and id(m) not in unlinked), key=lambda x: x[0])
    if not said:
        return r
    r.present = True
    read = [(t, got) for t, m in said if (got := _read(m))]
    if len(read) < len(said):
        r.findings.append(Finding("SOURCES_UNREADABLE", "L2", "warn", f"{len(said) - len(read)} of {len(said)} lists of connected programs could not be read"))
    if not read:
        return r
    start, end = log.start, log.end
    open_: dict[tuple[str, str], list[int]] = {}
    known: dict[tuple[str, str], Program] = {}

    def close(key):
        a, b = open_.pop(key)
        known.setdefault(key, Program(*key)).cuts.append((a, b))

    until = start  # watched up to here
    for i, (t, (every, topics)) in enumerate(read):
        if t > until:
            r.unwatched.append((until, t))
            if i:
                for key in list(open_):
                    close(key)
        now = {(p, topic) for topic, ps in topics.items() for p in ps}
        for key in list(open_):
            open_[key][1] = t
            if key not in now:
                close(key)
        for key in now - set(open_):
            open_[key] = [t, t]
        after = read[i + 1][0] if i + 1 < len(read) else end
        reach = after if after - t <= LATE * every * NS else t  # silent for longer: nothing is known past the last list
        for key in now:
            open_[key][1] = reach
        until = reach
    for key in list(open_):
        close(key)
    if until < end:
        r.unwatched.append((until, end))
    r.unwatched = [(a, b) for a, b in r.unwatched if b - a > 2 * NS]  # the first list comes a moment after the start
    r.programs = sorted(known.values(), key=lambda p: (p.topic, p.cuts[0][0], p.name))
    first = read[0][0]
    for p in r.programs:
        when = ", ".join(f"{fmt_rel(a, start)} to {fmt_rel(b, start)}" for a, b in p.cuts[:6])
        r.findings.append(Finding("SOURCE", "L2", "info", f"{p.name} could send commands on {p.topic}: {when}"))
    for a, p in r.came(start):
        if a > first:
            r.findings.append(Finding("SOURCE_JOINED", "L2", "info", f"{p.name} connected to {p.topic} at {fmt_rel(a, start)}, after the log had begun", a, a))
    seen = {p.topic for p in r.programs}
    lone: dict[str, int] = {}
    free = {t: _free(r, t, first, until) for t in seen}
    for m in log.messages:
        if free.get(m.topic) and any(a + NS < (t := time_of(m)) < b - NS for a, b in free[m.topic]):
            lone[m.topic] = lone.get(m.topic, 0) + 1
    for topic, n in sorted(lone.items()):
        r.findings.append(Finding("SOURCE_UNSEEN", "L2", "warn", f"{n} message(s) on {topic} arrived while the list names no program connected to it: the list and the log don't agree"))
    if r.unwatched:
        r.findings.append(Finding("SOURCES_GAP", "L2", "warn", "nobody was looking at which programs were connected between " + ", ".join(f"{fmt_rel(a, start)} and {fmt_rel(b, start)}" for a, b in r.unwatched[:6])))
    return r


def _free(r: SourcesResult, topic: str, start: int, end: int) -> list[tuple[int, int]]:
    """watched time without any program on the topic"""
    out, at = [], start
    for a, b in sorted([c for p in r.programs if p.topic == topic for c in p.cuts] + r.unwatched):
        if a > at:
            out.append((at, a))
        at = max(at, b)
    return out + ([(at, end)] if at < end else [])
