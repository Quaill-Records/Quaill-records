"""One log's answer in plain sentences, as data: a headline, what was looked for, and what the log can't show. The page
in the browser and any report made from a log use this, so that a stranger who checks the same file reads the same words.

There is no "verified" here on purpose: finding nobody is not proof that nobody drove."""
from __future__ import annotations

from .checks.completeness import CLOCK_SET
from .checks.leadarm import may_be_arm
from .checks.stated import check_stated, copied, cut_out, lost, skipped, taken_out
from .checks.owncmd import hint
from .checks.trace import may_be_command
from .findings import fmt_dur, fmt_rel
from .report import drove_rows

NS = 1_000_000_000
CLOCK_NS = 600 * NS  # a silence this long is often no silence but a clock that was set

CANT_SHOW = [
    "Whoever recorded the log decided what is in it. If somebody drove the robot through a system that wasn't recorded, the log doesn't show it.",
    "Short key presses, or a hidden joystick whose commands were smoothed, can be missed.",
    "It says nothing about whether the robot works well, or safely.",
]


def merged(stretches) -> list[list[int]]:
    out: list[list[int]] = []
    for a, b in sorted(tuple(x) for x in stretches):
        if out and a <= out[-1][1]:
            out[-1][1] = max(b, out[-1][1])
        else:
            out.append([a, b])
    return out


def without(cuts, taken) -> list[list[int]]:
    """cuts, minus the time in taken"""
    out, gone, i = [], merged(taken), 0
    for a, b in merged(cuts):
        while i < len(gone) and gone[i][1] <= a:  # both are in order: what ended before this stretch ended before the next, too
            i += 1
        for k in range(i, len(gone)):
            x, y = gone[k]
            if x >= b:
                break
            if a < y:
                if a < x:
                    out.append([a, x])
                a = max(a, y)
        if a < b:
            out.append([a, b])
    return out


def _missing(rep, silent, start, jumps=()) -> tuple[str, str, str]:
    set_ = "".join(f" The clock jumps ahead by {fmt_dur(b - a)} at {fmt_rel(a, start)}, and the senders' own numbers run on without a hole: it was set then." for a, b in jumps[:3])
    q, end = "Is part of the run missing?", rep.completeness.ending if rep.completeness else ""
    why = [f"Nothing was recorded from {fmt_rel(a, start)} to {fmt_rel(b, start)}." for a, b in silent[:4]] + ([f"And {len(silent) - 4} more such stretches."] if len(silent) > 4 else [])
    if not rep.log.messages:
        return q, "Yes, all of it", "There is no message in this file."
    broken = "" if rep.log.finalized else " The file also breaks off without its proper end, so its last part is gone too."
    if broken and not silent and not rep.log.steps and not any(g["hidden"] for g in rep.log.skips):
        return q, "Yes, the end", "The file breaks off without its proper end: the recorder was stopped while writing, or the last part was cut off or not copied. Nobody can tell from it how much is gone."
    if cut := sum(g["hidden"] for g in rep.log.skips):
        return q, f"Yes, about {fmt_dur(cut + sum(b - a for a, b in silent if not any(a <= g['to'] and g['from'] <= b for g in rep.log.skips if g['hidden'])))}", " ".join(["The senders' numbers show it, and the clock hides it.", *why]) + " Anybody could have been driving then." + broken
    if rep.log.steps:
        return q, f"Maybe, {fmt_dur(sum(g['size'] for g in rep.log.steps) + sum(b - a for a, b in silent))}", " ".join(["The senders' own times step ahead of the log's clock. A piece cut out looks like that, and so does a clock that was set.", *why]) + broken
    if maybe := [g for g in rep.log.skips if g.get("unsure")]:
        return q, f"Yes, about {fmt_dur(sum(g['unsure'] for g in maybe) + sum(b - a for a, b in silent))}", " ".join(["The senders' numbers show it. A lost connection does that, and so does a cut.", *why]) + " Anybody could have been driving then." + broken
    if not silent and rep.log.gone and cut_out(rep.log):
        return q, "Yes, messages", "There is no silence longer than two seconds, but messages that the recorder had numbered are gone. See the row about changes." + broken
    if silent:
        clock = " Or a clock was set forward then, and less is missing." if any(b - a >= CLOCK_NS for a, b in silent) else ""
        return q, f"Yes, {fmt_dur(sum(b - a for a, b in silent))}", " ".join(why) + clock + " Anybody could have been driving then." + set_ + broken
    if end == "unexplained":
        return q, "Maybe the end", "The recorder never said that it was stopping, so the run may have gone on."
    if end == "marked":
        return q, "No gap found", "There is no silence longer than two seconds, and the recorder said when it stopped."
    return q, "No gap found", "There is no silence longer than two seconds. Whether the recording started late or stopped early can't be seen." + set_


def _sealed(rep, broken) -> tuple[str, str, str]:
    q = "Was the log changed after recording?"
    if broken:
        return q, "Yes, or parts are missing", " ".join(f.message[0].upper() + f.message[1:] + "." for f in broken[:3])
    if not (rep.chain and rep.chain.present):
        if out := taken_out(rep.log):
            return q, "Yes, messages were taken out", out + "."
        if out := skipped(rep.log):
            return q, "Yes, a piece was cut out", out[0].upper() + out[1:] + "."
        if any(g.get("unsure") for g in rep.log.skips) or rep.log.counted or rep.log.freed or rep.log.steps or any(max(g["topics"].values()) >= 20 for g in rep.log.skips):  # that many of one sender in a row
            return q, "Maybe", " ".join(f.message[0].upper() + f.message[1:] + "." for f in check_stated(rep.log))
        return q, "Can't tell", "This log wasn't sealed while recording, so it could have been edited before it was shared." + (f" {why}." if (why := copied(rep.log)) else "") + (f" {few[0].upper()}{few[1:]}." if (few := lost(rep.log)) else "")
    links = "Each message was linked to the one before it while recording. Those links hold."
    if not rep.chain.witness_present:
        return q, "No change found", links + " There is no witness file, so a log cut short at the end would look whole."
    return q, "No change found", links


def _share(part: int, total: int) -> str:
    p = 100 * part / total
    return "under 1%" if 0 < p < 1 else "over 99%" if 99 < p < 100 else f"{p:.0f}%"


def _within(cuts, inside) -> list[list[int]]:
    return [[a, b] for x, y in cuts for p, q in inside if (a := max(x, p)) < (b := min(y, q))]


def counted(own: bool, start: int, total: int, person, unknown, moving=(), silent=(), jumps=()) -> str:
    """The split between a person and software, with the way it was counted: the same run gives other numbers by distance, by
    task, or with the stops left in, which make software look better. moving: when commands were moving the robot, if known."""
    if moving and 5 * sum(b - a for a, b in _within(person, merged(moving))) < sum(b - a for a, b in person):
        moving = ()  # the commands in this log don't cover what the person did
    end = start + total + sum(b - a for a, b in jumps)  # a clock that was set made the log look longer by these
    base = merged([*moving, *silent]) if moving else without([(start, end)], jumps)  # nobody knows whether it drove while nothing was recorded
    size = sum(b - a for a, b in base)
    of = lambda cuts: sum(b - a for a, b in _within(merged(cuts), base))
    u, p = of(unknown), of([*person, *unknown])
    p -= u
    longest, at = 0, start
    for a, b in [*merged([*person, *unknown]), [end, end]]:
        longest, at = max(longest, of([[at, a]]) if a > at else 0), max(at, b)
    rest = "software" if own else "no person found"
    split = f"a person {_share(p, size)}, {rest} {_share(size - p - u, size)}" + (f", unknown {_share(u, size)}" if u else "")
    how = f"Counted by time while the robot was being driven ({fmt_dur(size)}, stops left out{', time without a recording left in' if silent else ''})" if moving else "Counted by time over the whole recording, stops included"
    times = f" A person drove {'once' if len(person) == 1 else f'{len(person)} times'}; the longest stretch without one was {fmt_dur(longest)}{' of driving' if moving else ''}." if person else ""
    return f"{how}: {split}.{times}"


def facts(rep) -> dict:
    log, ct = rep.log, rep.control
    own = bool(ct.present and not ct.from_claims)
    start = next((g.t_end for g in rep.completeness.gaps if g.t_start < CLOCK_SET < g.t_end), log.start) if rep.completeness else log.start
    jumps = [(g.t_start, g.t_end) for g in rep.completeness.gaps if g.clock and g.t_end > start] if rep.completeness else []
    total = max(1, log.end - start - sum(b - a for a, b in jumps))
    broken = [f for f in rep.findings if f.severity == "fail" and f.level in ("L0", "L1")]
    hidden = merged([*((f.t_start, f.t_end) for f in ct.findings if f.code == "CONTROL_SUSPECT" and f.t_start is not None), *ct.operator_cuts])
    found = [(s.t_start, s.t_end) for s in ct.segments if s.who == "human"] if own else [(a, b) for a, b, *_ in drove_rows(rep)]
    unknown = merged((s.t_start, s.t_end) for s in ct.segments if s.who == "unknown") if own else []
    silent = merged((g.t_start, g.t_end) for g in rep.completeness.gaps if g.t_end > start and not g.clock) if rep.completeness else []
    nobody = [(s.t_start, s.t_end) for s in ct.segments if s.who == "nobody"] if own else []  # "disengaged", or a number that nobody defined
    nobody = _within(nobody, merged(ct.moving)) if ct.moving else [list(x) for x in nobody]
    stopped = bool(unknown)
    unknown = merged([*unknown, *silent, *nobody])
    chained = rep.chain.matched_ids if rep.chain and rep.chain.present else None
    loose = sorted({m.topic for m in log.messages if m.data is not None and id(m) not in chained and not m.topic.startswith("/quaill/") and (may_be_command(m.encoding, m.schema_name, m.data) or may_be_arm(m.schema_name))}) if chained is not None else []
    person = without([*found, *hidden], silent)
    unknown = without(unknown, person)
    p, u = (sum(b - a for a, b in x) for x in (person, unknown))
    of = f"of {fmt_dur(total)}"
    if broken:
        head, sub = "This log was changed or is incomplete", "What it says about who drove can't be relied on. The reasons are below."
    elif hidden:
        head, sub = "A person was probably driving while the log says software was", f"That was so for {fmt_dur(sum(b - a for a, b in hidden))}."
    elif u and (not p or 100 * u >= total):
        quiet = sum(b - a for a, b in silent)
        why = "Nothing was recorded for that long." if quiet >= u else ("The robot said that neither a person nor software was in control." if nobody and not stopped else "The robot didn't report it for that long.") if not quiet else f"Nothing was recorded for {fmt_dur(quiet)} of that, and the robot didn't report it for the rest."
        head, sub = f"Who was driving is unknown for {fmt_dur(u)} {of}", why + (f" A person {'drove' if own else 'probably drove'} for {fmt_dur(p)} of the rest." if p else "")
    elif p and own:
        head, sub = f"A person drove for {fmt_dur(p)} {of}", "The robot reported it itself, " + ("but this log wasn't sealed, so the reports could have been added or changed later." if chained is None else "but its commands weren't sealed, so they can't confirm it." if loose else "and its commands don't contradict it.")
    elif p:
        head, sub = f"A person probably drove for {fmt_dur(p)} {of}", "Worked out from the commands in the log."
    elif ct.doubts:
        head, sub = f"Who was driving can't be told for {fmt_dur(sum(b - a for a, b in merged((d.t_start, d.t_end) for d in ct.doubts)))} {of}", " ".join(f"{w[0].upper()}{w[1:]}." for w in list(dict.fromkeys(d.words for d in ct.doubts))[:3])
    elif own and loose:
        head, sub = "The robot reported no person driving, and that can't be checked", "Its commands weren't sealed with the rest of the log."
    elif own:
        head, sub = "The robot reported no person driving, and its commands don't contradict it", "That is not proof that nobody drove it."
    elif ct.stick_loose:
        head, sub = f"Who was driving can't be told: joystick-type messages changed for {fmt_dur(sum(b - a for a, b, _ in ct.stick_loose))}", "No drive command in this log could be matched to them. If they came from a joystick and reached the motors, a person was driving then."
    elif not ct.arms and not ct.wheels:
        head, sub = "This log can't show who was driving", " ".join(["It has no drive commands of a kind that this tool reads.", hint(log)]).strip()
    elif ct.planned and not ct.wheels:
        b = ct.planned[0]
        head, sub = "Software probably moved the arm", f"Its motion jolts every {b['seconds']:.2g} s, over and over: it was worked out in pieces of that length. No recording of a person did that so far." + (" The beat stops in some places, and those are worth a look." if b["without"] else "")
    elif ct.arms and not ct.wheels:
        head, sub = "This log can't show who moved the robot", "It has moving joints and no drive commands. A person moving an arm is found in one way only: a second, measured arm that the robot copied. None is in this log."
    else:
        head, sub = "No sign of a person driving was found", "That is not proof that nobody drove it."
    rows = [_sealed(rep, broken), _missing(rep, silent, start, jumps)]
    if own:
        rows.append(("Did the robot report who drove?", "Yes", f"Not for {fmt_dur(u)}." if u else "The whole time it was recording."))
        rows.append(("Commands from a person during software driving?", "Found" if hidden else "Can't tell" if loose else "None found",
                     " ".join(f"{fmt_rel(a, start)} to {fmt_rel(b, start)}." for a, b in hidden[:8]) if hidden else f"The commands on {', '.join(loose[:4])} were not sealed: anybody could have added or changed them." if loose else "Commands made by a joystick, and a second arm that the robot copied, were looked for."))
    else:
        rows.append(("Did the robot report who drove?", "No", "Who drove is worked out from the commands instead."))
        stick = any(why in ("stick", "shared", "steps") for _, _, _, why, _ in ct.driven)
        rows.append(("Commands made by a joystick?", "Found" if stick else "Can't tell" if ct.doubts else "None found" if ct.wheels else "Can't tell", f"{ct.doubts[0].words[0].upper()}{ct.doubts[0].words[1:]}." if ct.doubts and not stick else "Looked for by their timing and their steps." if stick or ct.wheels else "A joystick was moved, and nothing in the log shows where its numbers went." if ct.stick_loose else "There are no drive commands in this log."))
        rows.append(("A second arm that the robot copied?", "Found" if any(f.code == "ARM_FOLLOWED" for f in ct.findings) else "None found", "The jitter of the arm in somebody's hands would be in the robot's commands." + (" Without one, who moved the arm can't be told." if ct.arms else "")))
        if ct.arms:
            b = ct.planned[0] if ct.planned else None
            gone = [f"{fmt_rel(x, start)} to {fmt_rel(y, start)}." for x, y in b["without"]] if b else []
            rows.append(("Was the arm's motion planned in pieces, as learned software does?", "Found" if b else "None found", (f"On {b['topic']}, every {b['steps']} messages." + (f" Not from {' '.join(gone[:4])}" + (f" And {len(gone) - 4} more." if len(gone) > 4 else "") + " Something else may have moved it then." if gone else "")) if b else "That says nothing: some software leaves no such mark."))
    src = rep.sources
    if src and src.present:
        came = [(t, q) for t, q in src.came(log.start) if t - log.start > NS]
        names = sorted({q.name for q in src.programs})
        what = " ".join(f"{n} on {', '.join(sorted({q.topic for q in src.programs if q.name == n}))}." for n in names[:6]) + (f" And {len(names) - 6} more." if len(names) > 6 else "")
        late = "".join(f" {q.name} connected at {fmt_rel(t, start)}." for t, q in came[:4])
        dark = f" Nobody looked for {fmt_dur(sum(b - a for a, b in src.unwatched))}." if src.unwatched else ""
        rows.append(("Which programs could send it commands?", f"{len(names)} connected" if names else "None seen", (what + late + dark + " Programs name themselves.").strip()))
    split = "" if broken or (not ct.wheels and not own and not p) else counted(own, start, total, person, unknown, ct.moving, silent, jumps)
    return {"split": split, "timeline": bool(person or ct.wheels and not ct.stick_loose), "head": head, "sub": sub, "own": own, "total": total, "start": start, "person": person, "unknown": unknown, "silent": silent, "hidden": hidden, "rows": rows, "cant": CANT_SHOW, "sha": log.sha256, "size": log.size}
