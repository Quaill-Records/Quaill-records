"""Does a log still hold what its recorder says it wrote? This needs no seal, so it works on any robot's log.

A ROS 2 database file numbers its messages 1, 2, 3 without a break, and the recorder never deletes one. A hole in the numbers is a message
that was taken out, and its neighbours say when. In a ROS 1 bag each sender numbered its own messages; when several senders skip numbers at the
same instant and the clock doesn't show the time that this takes, a piece was cut out and the times were moved back. A bag's metadata.yaml and an MCAP file's summary say how many messages each topic has.
Somebody who writes the whole log again with new numbers and counts isn't found."""
from __future__ import annotations

import sqlite3
import struct
from bisect import bisect_left, bisect_right
from collections import Counter
from collections.abc import Iterable
from statistics import median

from .inner import drives, drove_on
from .pasted import in_words, pasted
from ..findings import NS, Finding, fmt_dur, fmt_rel
from ..mcapio import LogFile

LONG = 2 * NS  # a hole this long can hide that somebody drove
FEW = 20  # more holes than this, all short: a smaller copy with only some kinds of messages


def holes(con: sqlite3.Connection) -> tuple[list[tuple[int | None, int, int]], int]:
    """([(time before, time after, messages gone)], freed pages) of one ROS 2 database file. No time before: they were the first ones."""
    if "INTEGER PRIMARY KEY" not in str(con.execute("SELECT sql FROM sqlite_master WHERE name = 'messages'").fetchone()).upper():
        return [], 0  # not the recorder's own table
    freed = con.execute("PRAGMA freelist_count").fetchone()[0]
    first, last, n = con.execute("SELECT min(id), max(id), count(*) FROM messages NOT INDEXED").fetchone()
    if not n or first < 1 or last == n:
        return [], freed
    out, before, t0 = [], 0, None
    for i, t in con.execute("SELECT id, timestamp FROM messages NOT INDEXED ORDER BY id"):
        if i != before + 1:
            out.append((t0, int(t), i - before - 1))
        before, t0 = i, int(t)
    return out, freed


HIDDEN = NS // 4  # numbers that skip this much more time than the clock shows


class Skips(list):
    """the places where numbers skip, and `run_on`: long silences over which every sender goes on with its very next number"""

    run_on: list = []  # noqa: RUF012
    holes: dict = {}  # noqa: RUF012   {topic: when its numbers didn't go on by one}, for the topics whose numbers can be used


SILENT = 10 * NS  # and ten times as long as the sender usually waits


def _run_on(silences: list[tuple[int, int, bool]]) -> list[tuple[int, int]]:
    groups: list[list] = []
    for a, b, whole in sorted(silences):
        if groups and a < groups[-1][1]:
            groups[-1] = [max(a, groups[-1][0]), min(b, groups[-1][1]), groups[-1][2] + 1, groups[-1][3] and whole]
        else:
            groups.append([a, b, 1, whole])
    return [(a, b) for a, b, n, whole in groups if n > 1 and whole and b > a]


def skips(numbers: dict[str, list[tuple[int, int]]]) -> list[dict]:
    """numbers: {topic, or topic\\0sender: [(the sender's number, time)]} in the order of the file. Where senders skip numbers: [{"from", "to", "topics": {topic: how many},
    "hidden": ns that the numbers took and the clock doesn't show, or 0}]. A topic whose numbers don't run 1, 2, 3 (several senders, thinned out) isn't used."""
    found, pace, times, silences, holes = [], {}, {}, [], {}
    for topic, v in numbers.items():
        steps = [(b[0] - a[0], a[1], b[1], a[0]) for a, b in zip(v, v[1:], strict=False)]
        ones = sum(n == 1 for n, *_ in steps)
        if ones < 20 or ones < 0.95 * len(steps):
            continue
        pace[topic], times[topic] = median((b[1] - a[1]) / 20 for a, b in zip(v, v[20:], strict=False)), sorted(t for _, t in v)  # 20 at a time: messages can arrive in bundles
        have = sorted({n for n, _ in v})
        holes.setdefault(topic.partition("\0")[0], []).extend(t for n, a, b, _ in steps if n != 1 for t in (a, b))
        silences += [(a, b, n == 1) for n, a, b, _ in steps if b - a >= max(SILENT, 10 * pace[topic])]
        for k, (n, a, b, first) in enumerate(steps):
            if not 1 < n < 10**7 or not (gone := have[bisect_right(have, first)] - first - 1):
                continue  # one that only came late
            # the pace of this moment, since some send faster while they move; and the ten seconds around it: after an outage many arrive at once, and the clock has shown that time already
            near = [(v[j][1] - v[i][1]) / (v[j][0] - v[i][0]) for i, j in ((max(0, k - 20), k), (k + 1, min(len(v) - 1, k + 21))) if v[j][0] > v[i][0] and v[j][1] > v[i][1]]
            i, j = bisect_left(v, a - 10 * NS, 0, k, key=lambda x: x[1]), min(len(v) - 1, bisect_right(v, b + 10 * NS, k + 1, key=lambda x: x[1]))
            over = min((gone + 1) * min([pace[topic], *near]) - (b - a), (v[j][0] - v[i][0]) * pace[topic] - (v[j][1] - v[i][1]))
            found.append((a, b, topic.partition("\0")[0], gone, over))

    def there(topic: str, a: int, b: int) -> bool:
        """was this sender at work just before a and just after b?"""
        t, near = times[topic], 5 * pace[topic]
        i, j = bisect_right(t, a), bisect_left(t, b)
        return i > 0 and j < len(t) and a - t[i - 1] <= near and t[j] - b <= near

    groups = Skips()
    groups.run_on, groups.holes = _run_on(silences), holes
    for a, b, topic, n, over in sorted(found):
        if groups and a < groups[-1]["to"]:
            groups[-1]["to"] = max(b, groups[-1]["to"])
        else:
            groups.append({"from": a, "to": b, "topics": Counter(), "over": []})
        groups[-1]["topics"][topic] += n
        groups[-1]["over"].append(over)
    for g in groups:
        over = sorted(x for x in g.pop("over") if x > HIDDEN)
        size = median(over) if len(over) > 1 else 0
        agree = [x for x in over if abs(x - size) <= max(HIDDEN, size / 4)]
        due = [t for t, p in pace.items() if 2 * p < size and there(t, g["from"], g["to"])] if size else []  # the senders that must have skipped too
        g["hidden"] = int(size) if len(agree) > 1 and 2 * len(agree) > len(due) else 0
    return groups


def doubtful(log: LogFile) -> None:
    """Moves the skips that a bad network makes as well from "hidden" to "unsure". Two of them: the recorder lost its connection and its clock was
    set back meanwhile, which leaves a silence in the log; or it ran behind and a backlog was dropped, after which the messages are only as old as usual.
    Moving the later times back leaves no silence, and messages that arrive before they were sent."""
    if not any(g["hidden"] for g in log.skips):
        return
    times, rows = [m.log_time for m in log.messages], {}
    for m in log.messages:
        if m.stamp:
            rows.setdefault(m.topic, []).append((m.log_time, m.log_time - m.stamp))
    for g in log.skips:
        if not g["hidden"]:
            continue
        near = times[max(0, bisect_left(times, g["from"]) - 1) : bisect_right(times, g["to"]) + 1]
        silence = max((b - a for a, b in zip(near, near[1:])), default=0)
        lags = []
        for t in g["topics"]:
            v = rows.get(t, [])
            before, after = v[: bisect_right(v, g["from"], key=lambda x: x[0])][-25:], v[bisect_left(v, g["to"], key=lambda x: x[0]) :][:25]
            if before and after:
                lags.append((median(x for _, x in before), median(x for _, x in after)))
        old, new = (median(x) for x in zip(*lags)) if lags else (0, 0)
        if silence >= NS // 2 or not lags or old - new > g["hidden"] / 2 and new > -NS // 20:
            g["unsure"], g["hidden"] = g["hidden"], 0


def skipped(log: LogFile, which: str = "hidden") -> str:
    """the places where several senders skip numbers and the clock hides it, in words, or nothing. which: "hidden" or "unsure" """
    cut = [g for g in log.skips if g.get(which)]
    if not cut:
        return ""
    each = "; ".join(f"about {fmt_dur(g[which])} at {fmt_rel(g['from'], log.start)}, where {len(g['topics'])} senders skip {sum(g['topics'].values()):,} numbers at once" for g in sorted(cut, key=lambda g: -g[which])[:5]) + (f"; and {len(cut) - 5} more places" if len(cut) > 5 else "")
    why = "Each sender numbers its own messages, and the clock doesn't show the time that those numbers took"
    if which == "unsure":
        return f"messages are missing, and the clock hides how long that was: {each}. {why}. A cut with the later times moved back looks like that. Honest recordings can look like it too: the recorder lost its connection and its clock was set back meanwhile, or it ran behind and a backlog of old messages was dropped"
    return f"a piece was cut out and the later times were moved back: {each}. {why}. The same happens when a recording is played with its pauses skipped and recorded again, or, rarely, when the recorder's clock was set back by just as much as it had missed"


def lost(log: LogFile) -> str:
    """numbers missing where the clock hides nothing: removed, or never recorded"""
    rest = [g for g in log.skips if not g["hidden"] and not g.get("unsure") and (max(g["topics"].values()) >= 10 or len(g["topics"]) > 1)]
    if not rest:
        return ""
    total: Counter = Counter()
    for g in rest:
        total.update(g["topics"])
    where = f"at {fmt_rel(rest[0]['from'], log.start)}" if len(rest) == 1 else f"in {len(rest):,} places, first at {fmt_rel(rest[0]['from'], log.start)}"
    return f"{sum(total.values()):,} messages of {', '.join(t for t, _ in total.most_common(3))}{f' and {len(total) - 3} more topics' if len(total) > 3 else ''} are missing {where}. Their senders numbered them. They were removed, or they never reached the recorder"


def sender_stamp(encoding: str, data: bytes, at: int) -> int:
    """the time that the sender put at the beginning of its message, or 0 when there is none within a day of the log's time"""
    if encoding == "cdr" and len(data) >= 12:
        sec, ns = struct.unpack_from("<iI" if data[1] & 1 else ">iI", data, 4)
    elif encoding == "ros1" and len(data) >= 16:
        sec, ns = struct.unpack_from("<II", data, 4)
    else:
        return 0
    t = sec * NS + ns
    return t if ns < NS and sec > 0 and abs(t - at) < 86_400 * NS else 0


def stamp_steps(stamps: dict[str, list[tuple[int, int]]]) -> list[dict]:
    """stamps: {topic: [(time in the log, the sender's own stamp)]}. Where the senders' clocks step ahead of the log's for good, together:
    [{"at", "size": ns, "senders": how many, "of": how many were at work}]. A recorder that falls behind comes back to its old lag, and a
    recorder whose clock is set makes the log's times jump, not the stamps. Neither is a step here. Fewer than three senders prove too little:
    one camera or one lidar often has two topics and one clock."""
    steps, lags, times = [], {}, {}
    for topic, v in stamps.items():
        v = sorted(v)
        if len(v) < 20 or sum(s > 0 for _, s in v) < len(v):
            continue  # a stamp that was never set
        lag = [t - s for t, s in v]
        lags[topic], times[topic], mine = lag, [t for t, _ in v], []
        returns = [(b[0], a[1] - b[1]) for a, b in zip(v, v[1:], strict=False) if a[1] - b[1] > HIDDEN]  # the stamps run backwards here: the log's clock was set back
        back = [t for t, _ in returns]
        for i in range(5, len(v) - 5):
            size = lag[i - 1] - lag[i]
            if size <= HIDDEN or v[i][1] - v[i - 1][1] < size:
                continue
            if any(d > size / 2 for _, d in returns[bisect_left(back, v[i][0] - 2 * size) : bisect_right(back, v[i][0] + 2 * size)][:50]):
                continue
            before, after = median(lag[max(0, i - 25) : i]), median(lag[i : i + 25])
            if abs(before - after - size) > max(NS // 10, size / 5):
                continue
            low = sorted(lag[:i])[i // 50]  # the least lag it ever had until now: a recorder that catches up only comes back to it
            if low - after > size / 2:
                mine.append((v[i - 1][0], v[i][0], topic, before - after))
            if len(mine) > 100:
                break  # no clock does that so often
        steps += mine if len(mine) <= 100 else []
    groups: list[list] = []
    for x in sorted(steps):
        if groups and x[0] <= groups[-1][0][1] + NS // 2:
            groups[-1].append(x)
        else:
            groups.append([x])
    out = []
    for g in groups:
        size = median(x[3] for x in g)
        a, b = min(x[0] for x in g), max(x[1] for x in g)
        with_it = {x[2] for x in g if abs(x[3] - size) <= max(NS // 10, size / 5)}
        there = 0
        for topic, t in times.items():
            i, j = bisect_right(t, a), bisect_left(t, b)
            there += i >= 5 and len(t) - j >= 5 and t[j] - t[i - 1] < 5 * NS + b - a
        if len(with_it) > 2 and 2 * len(with_it) > there:
            out.append({"at": a, "topics": sorted(with_it), "size": int(size), "senders": len(with_it), "of": max(there, len(with_it))})
    return out


def stepped(log: LogFile) -> str:
    """the places where the stamps step ahead of the log's clock, in words, or nothing"""
    if not log.steps:
        return ""
    each = "; ".join(f"{fmt_dur(g['size'])} at {fmt_rel(g['at'], log.start)} ({g['senders']} of {g['of']} senders)" for g in sorted(log.steps, key=lambda g: -g["size"])[:5])
    more = f"; and {len(log.steps) - 5} more places" if len(log.steps) > 5 else ""
    return f"time is gone that the log's clock doesn't show: {each}{more}. Each sender puts its own time in its messages, and there those times step ahead together and stay ahead. That is what a cut with the later times moved back looks like. Honest logs can look like it too: the robot's clock was set forward at that moment while another computer recorded, a backlog of old messages was dropped, or two runs were played and recorded again as one"


def fewer(stated: dict[str, int], have: Counter) -> dict[str, tuple[int, int]]:
    """{topic: (stated, here)} where they differ, topics that the log doesn't mention included"""
    return {t: (stated.get(t, 0), have.get(t, 0)) for t in {**stated, **have} if stated.get(t, 0) != have.get(t, 0)} if stated else {}


def yaml_counts(info: dict) -> dict[str, int]:
    out: Counter = Counter()
    rows = info.get("topics_with_message_count")
    for r in rows if isinstance(rows, list) else ():
        n, about = (r.get("message_count"), r.get("topic_metadata")) if isinstance(r, dict) else (None, None)
        if isinstance(n, int) and isinstance(about, dict) and isinstance(about.get("name"), str):
            out[about["name"]] += n
    return dict(out)


def yaml_types(info: dict) -> dict[str, tuple[str, str]]:
    rows, out = info.get("topics_with_message_count"), {}
    for r in rows if isinstance(rows, list) else ():
        about = r.get("topic_metadata") if isinstance(r, dict) else None
        if isinstance(about, dict) and isinstance(about.get("name"), str):
            out[about["name"]] = (str(about.get("type")), str(about.get("serialization_format") or "cdr"))
    return out


def _length(h) -> int:
    return h[1] - h[0] if h[0] is not None else 0


def cut_out(log: LogFile) -> list:
    """the holes that can hide a drive; none of them if this looks like a smaller copy"""
    if len(log.gone) <= FEW:
        return log.gone
    span = max(1, log.end - log.start)
    parts = {min(19, 20 * (h[1] - log.start) // span) for h in log.gone}
    if len(parts) < 8:  # a smaller copy loses messages everywhere. These are gone from one part of the log only.
        out: list = []
        for h in sorted(log.gone, key=lambda h: h[1]):
            if out and h[0] is not None and out[-1][0] is not None and h[0] - out[-1][1] <= max(LONG, span // 50):
                out[-1] = (out[-1][0], h[1], out[-1][2] + h[2], out[-1][3] + 1)
            else:
                out.append((*h, 1))
        return out
    usual = sorted(h[2] for h in log.gone)[19 * len(log.gone) // 20]  # in a smaller copy no hole is much larger than the others
    return [h for h in log.gone if _length(h) > LONG or h[2] > max(50, 10 * usual)]


def taken_out(log: LogFile) -> str:
    """the holes in words, or nothing"""
    if not log.gone:
        return ""
    n, cut = sum(h[2] for h in log.gone), cut_out(log)
    rest = n - sum(h[2] for h in cut) if cut else 0
    n -= rest
    text = f"{n:,} message{'s were' if n > 1 else ' was'} taken out: the recorder numbers them without a break, and those numbers are missing"
    if not cut:
        return text + f". They're missing in {len(log.gone):,} places all through the log, so this is probably a smaller copy that keeps only some topics"
    at = lambda h: f"{h[2]:,} before the first one" if h[0] is None else f"{h[2]:,} at {fmt_rel(h[0], log.start)}" + (f", in {h[3]:,} places within {fmt_dur(_length(h))}" if len(h) > 3 and h[3] > 1 else f", where {fmt_dur(_length(h))} have nothing" if _length(h) > LONG else "")
    return text + ". " + "; ".join(map(at, sorted(cut, key=lambda h: -h[2])[:5])) + (f"; and {len(cut) - 5} more places" if len(cut) > 5 else "") + (f". Another {rest:,} are missing in {len(log.gone) - sum(h[3] if len(h) > 3 else 1 for h in cut):,} small places all through the log, as in a copy that keeps only some topics" if rest else "")


def other_counts(log: LogFile) -> str:
    rows: Iterable = sorted(log.counted.items(), key=lambda x: -abs(x[1][0] - x[1][1]))
    return "; ".join(f"{t}: {a:,} stated, {b:,} here" for t, (a, b) in list(rows)[:5]) + (f"; and {len(log.counted) - 5} more topics" if len(log.counted) > 5 else "")


def copied(log: LogFile) -> str:
    """a ROS 2 MCAP that the ROS recorder didn't write: it signs with libmcap, and scripts that cut or convert logs with other names"""
    name = log.library.strip()
    if log.profile != "ros2" or not log.kind.startswith("mcap") or not name.lower().startswith(("mcap-python", "python mcap", "rosbags", "mcap go", "mcap-go")):
        return ""
    return f"The file was written by {name[:60]}, not by the usual ROS 2 recorder, which signs as libmcap. So it's probably a copy or a conversion, and what was left out of it can't be seen"


def made_up(log: LogFile) -> str | None:
    """does this look like a simulator's log, or a program's? A real clock doesn't stop at whole milliseconds, on every sender, every time"""
    kinds = {m.schema_name or "" for m in log.messages}
    own = sorted(k for k in kinds if k.lower().split("/")[0].startswith(("gazebo_", "ros_gz_", "ignition")))
    if own:
        return f"this log holds messages that a simulator sends ({', '.join(own[:3])}). It was probably recorded in a simulation"
    if any(k.split("/")[0] == "rosgraph_msgs" and k.endswith("/Clock") for k in kinds):
        return "a program told all others what time it is (rosgraph_msgs/Clock). That is done in a simulation, or when an older recording is played again. This is probably no first recording of a real robot"
    seen: Counter[str] = Counter()
    for m in log.messages:
        if m.stamp and not m.topic.startswith("/quaill/"):
            if m.stamp % 1_000_000:
                return None
            seen[m.topic] += 1
    often = [t for t, n in seen.items() if n >= 50]
    if len(often) < 2:
        return None
    return f"every time that the {len(often)} senders put into their messages is a whole number of milliseconds ({sum(seen.values()):,} of them). Real robots' clocks are finer. So the messages probably come from a simulator or were made up, unless a program shortened the times"


def check_stated(log: LogFile) -> list[Finding]:
    F = []
    doubtful(log)
    if log.steps is None:
        stamps: dict[str, list[tuple[int, int]]] = {}
        for m in log.messages:
            if not m.topic.startswith("/quaill/"):
                stamps.setdefault(m.topic, []).append((m.log_time, m.stamp))
        log.steps = [] if any(g["hidden"] or g.get("unsure") for g in log.skips) else stamp_steps(stamps)  # the senders' numbers say it already, and more surely
    holes = getattr(log.skips, "holes", {})
    whole = lambda g: sum(t in holes for t in g["topics"]) > 2 and not any(abs(t - g["at"]) < 5 * NS for k in g["topics"] for t in holes.get(k, ()))
    if set_ := [g for g in log.steps if whole(g)]:  # what those senders sent is all here: their clock was set
        log.steps = [g for g in log.steps if not whole(g)]
        each = "; ".join(f"{fmt_dur(g['size'])} at {fmt_rel(g['at'], log.start)}" for g in set_[:5]) + (f"; and {len(set_) - 5} more places" if len(set_) > 5 else "")
        F.append(Finding("CLOCK_WAS_SET", "L0", "info", f"the times that the senders put in their messages step ahead of the log's clock ({each}), and their own numbers run on without a hole. So nothing that they sent is missing: the robot's clock was set forward while another computer recorded. Only a cut after which somebody also wrote new numbers into every message would look the same", set_[0]["at"], set_[-1]["at"]))
    if log.gone:
        cut = [h for h in cut_out(log) if h[0] is not None]
        F.append(Finding("MESSAGES_TAKEN_OUT", "L0", "fail" if cut_out(log) else "warn", taken_out(log), min((h[0] for h in cut), default=None), max((h[1] for h in cut), default=None)))
    if text := skipped(log):
        cut = [g for g in log.skips if g["hidden"]]
        F.append(Finding("PIECE_CUT_OUT", "L0", "fail", text, min(g["from"] for g in cut), max(g["to"] for g in cut)))
    if text := skipped(log, "unsure"):
        cut = [g for g in log.skips if g.get("unsure")]
        F.append(Finding("PIECE_MAY_BE_GONE", "L0", "warn", text, min(g["from"] for g in cut), max(g["to"] for g in cut)))
    if getattr(log.skips, "run_on", []):  # some senders may pause while others go on: then no clock was set
        times = [m.log_time for m in log.messages]
        log.skips.run_on = [(a, b) for a, b in log.skips.run_on if bisect_right(times, a) == bisect_left(times, b)]
    if jumps := getattr(log.skips, "run_on", []):
        a, b = jumps[0]
        F.append(Finding("CLOCK_WAS_SET", "L0", "info", f"the clock jumps from {fmt_rel(a, log.start)} to {fmt_rel(b, log.start)}, and the senders' own numbers run on without a hole. So nothing that they sent is missing: the clock was set forward, or the whole robot was asleep" + (f". And {len(jumps) - 1} more such places" if len(jumps) > 1 else ""), a, b))
    if text := stepped(log):
        F.append(Finding("STAMPS_STEP_AHEAD", "L0", "warn", text, log.steps[0]["at"], log.steps[-1]["at"]))
    felt: dict[str, list[tuple]] = {}
    for m in log.messages:
        if m.felt:
            felt.setdefault(m.topic, []).append((m.log_time, *m.felt))
    for topic, rows in felt.items():
        if copies := pasted(rows):
            text = f"{topic}: its {in_words(copies, lambda t: fmt_rel(t, log.start))} A real sensor is too noisy to do that. Either a piece was copied over another, or a recording was played in a loop, or this is a simulation"
            F.append(Finding("READINGS_COPIED", "L0", "warn", text, copies[0]["from"], copies[0]["to"]))
    drove: dict[str, list[tuple]] = {}
    for m in log.messages:
        if m.motion and m.placed:
            drove.setdefault(m.topic, []).append(((m.motion[0] or m.log_time) / NS, *m.placed, *m.motion[1:], m.log_time))
    for topic, rows in drove.items():
        rows.sort()
        on = drove_on([(*r[:7], r[7] / NS) for r in rows]) if rows[0][0] > 1 and not log.steps else []
        if on:
            each = "; ".join(f"about {g['size']:g} s at {fmt_rel(int(g['at'] * NS), log.start)}, in which it went {g['metres']:g} m and turned {g['degrees']:g} degrees" for g in on[:4]) + (f"; and {len(on) - 4} more places" if len(on) > 4 else "")
            F.append(Finding("DROVE_ON", "L0", "warn", f"time is gone that the log's clock doesn't show: {each}. {topic} puts its own time in its messages. There that time steps ahead for good, and the robot went on for just as long. A clock that was only set wouldn't have moved it. So a piece was probably cut out and the later times moved back", int(on[0]["at"] * NS), int(on[0]["at"] * NS)))
        d = drives([r[:7] for r in rows])
        if d and d["places"]:
            told = [r[0] for r in rows]  # by the sender's clock; the report goes by the recorder's
            when = lambda s: rows[min(len(rows) - 1, bisect_left(told, s))][7]  # noqa: E731
            named = "; ".join(f"{fmt_rel(when(p['from']), log.start)} to {fmt_rel(when(p['to']), log.start)}, {p['metres']:g} m and {p['degrees']:g} degrees off" for p in d["places"][:4]) + (f"; and {len(d['places']) - 4} more places" if len(d["places"]) > 4 else "")
            text = f"{topic}: the speed that it recorded, added up, doesn't give the place that it reports ({named}). Everywhere else in this log it does. A robot that corrects its place by a laser or a motion sensor does that too, and so does a clock that was set back. Otherwise the numbers were changed or a piece was cut out there"
            F.append(Finding("MOVEMENT_DISAGREES", "L0", "info", text, when(d["places"][0]["from"]), when(d["places"][0]["to"])))
    if text := made_up(log):
        F.append(Finding("PROBABLY_SIMULATED", "L0", "info", text))
    if text := lost(log):
        F.append(Finding("NUMBERS_MISSING", "L0", "warn", text))
    if log.freed and not log.gone:
        F.append(Finding("DATABASE_HAD_MORE", "L0", "warn", f"the database file has {log.freed} emptied page(s): something was deleted from it, and a recorder only adds"))
    if log.counted:
        F.append(Finding("COUNTS_DIFFER", "L0", "warn", f"the log doesn't hold as many messages as it says ({other_counts(log)}). Some were removed or added, or the recorder counted messages it then couldn't store"))
    if hidden := {t: here for t, (said, here) in log.counted.items() if not said and here}:
        names = ", ".join(f"{t} ({n:,} messages)" for t, n in sorted(hidden.items(), key=lambda x: -x[1])[:4]) + (f" and {len(hidden) - 4} more" if len(hidden) > 4 else "")
        F.append(Finding("NOT_IN_ITS_OWN_LIST", "L0", "warn", f"the log's own list doesn't name {names}, or calls it something else, but the messages are in the file. Programs that go by the list don't show them; this report used them"))
    if text := copied(log):
        F.append(Finding("WRITTEN_BY_A_SCRIPT", "L0", "info", text))
    return F
