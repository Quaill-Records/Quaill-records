"""Somebody says a run was autonomous, or that a person drove it. Does the log fit that?

For a contest, a buyer of recordings, or a video that says "autonomous": they have somebody's word and a file. The answer is about
the file only. "Nothing against it" is no proof, and whoever made the log decided what is in it."""
from __future__ import annotations

from dataclasses import replace

from .findings import NS, clean, fmt_dur, fmt_rel
from .plain import facts, merged, without

NO, YES, OPEN, UNKNOWN = "THE LOG DOESN'T FIT THAT", "THE LOG FITS THAT", "NOTHING IN THE LOG IS AGAINST THAT", "THE LOG CAN'T TELL"
EXIT = {YES: 0, OPEN: 3, NO: 1, UNKNOWN: 3}  # "nothing against it" is no yes: a script must not take it for one
SAID = {"autonomous": "software drove the whole time", "person": "a person drove the whole time"}
ALMOST = 0.95


def _when(cuts, start) -> str:
    return ", ".join(f"{fmt_rel(a, start)} to {fmt_rel(b, start)}" for a, b in cuts[:6]) + (f" and {len(cuts) - 6} more" if len(cuts) > 6 else "")


def _size(cuts) -> int:
    return sum(b - a for a, b in cuts)


ADDED = "This log wasn't sealed while recording, so {what} could have been added or changed later"


def _beat(ct, start: int, end: int) -> tuple[str, str]:
    """An arm's motion in pieces speaks for software, for that arm and that time only. It is easily put into a file, so it is never a yes."""
    beat = ct.planned[0]
    if beat["without"]:
        return UNKNOWN, f"Software moved the arm for most of it, but its beat is missing from {_when(beat['without'], start)}. A person may have taken over, or the arm stood still."
    on = f"The motion on {beat['topic']} was worked out in pieces of {beat['seconds']:.2g} s, as learned software does it"
    if bare := [t for t in ct.arms if t not in {p["topic"] for p in ct.planned}]:
        return UNKNOWN, f"{on}. No such mark is on {', '.join(bare[:4])}{f' and {len(bare) - 4} more' if len(bare) > 4 else ''}: either that only repeats or measures the same motion, or something else moved it."
    if rest := [x for x in without([(start, end)], beat["with"]) if x[1] - x[0] > 2 * NS]:
        return UNKNOWN, f"{on}, but there was no such motion from {_when(rest, start)}, and nothing shows who moved the robot then."
    return OPEN, f"{on}, all the way through. That is no proof: somebody who knows this can put it into a file."


def log_fits(rep, said: str) -> tuple[str, str]:
    """a setup file is somebody's word: it never makes a yes, and where it changes the answer, the answer says so"""
    got = _log_fits(rep, said)
    if rep.setup is None or rep.error or rep.log is None:
        return got
    alone = _log_fits(replace(rep, control=rep.alone), said) if rep.alone else got
    if got[0] == YES and (alone[0] != YES or rep.log.own_commands):
        return OPEN, f"{got[1]} But that is so only if the setup file is right about its topics. The log alone doesn't show it."
    if got[0] == OPEN and said == "autonomous" and (bad := [f for f in rep.format_findings if f.code == "SETUP_NOT_USED"]):
        return UNKNOWN, f"{bad[0].message[0].upper()}{bad[0].message[1:]}."
    if got[0] != alone[0]:
        return got[0], f"{got[1]} That relies on the setup file. Without it the answer is: {alone[0].lower()}."
    return got


def _log_fits(rep, said: str) -> tuple[str, str]:
    if rep.error or rep.log is None:
        return UNKNOWN, f"It can't be read: {rep.error}."
    f, ct = facts(rep), rep.control
    person, start, beat = f["person"], f["start"], ct.planned[0] if ct.planned and not ct.wheels else None
    if any(x.severity == "fail" and x.level in ("L0", "L1") for x in rep.findings):
        return UNKNOWN, "It was changed or is incomplete, so nothing in it can be relied on."
    sealed = bool(rep.chain and rep.chain.present)
    found = f["hidden"] or ct.seconded  # by the commands, not by the robot's word
    if said == "autonomous":
        if person and f["own"] and not sealed and not found:
            return UNKNOWN, f"The log's own reports say that a person drove from {_when(person, start)}. {ADDED.format(what='these reports')}, and nothing else in it shows a person."
        if person:
            sticks = sorted({x[4] for x in ct.driven if x[3] in ("stick", "shared") and x[4]})
            why = f" That goes by the joystick messages on {', '.join(sticks)}: software can send such messages too." if sticks else " Its speeds are spaced like a gamepad's: software that picks from a list of speeds can look like that." if any(x[3] == "steps" for x in ct.driven) else " That goes by what the setup file says about its topics." if any(x[3] == "told" for x in ct.driven) else ""
            return NO, f"A person {'drove' if f['own'] and not f['hidden'] else 'probably drove'} from {_when(person, start)}.{why}" + ("" if sealed else f" {ADDED.format(what='messages')}.")
        if f["silent"]:
            return UNKNOWN, f"Nothing was recorded from {_when(f['silent'], start)}."
        if lost := [g for g in rep.log.skips if g.get("unsure")]:
            return UNKNOWN, f"Messages are missing at {', '.join(fmt_rel(g['from'], start) for g in lost[:6])}, about {fmt_dur(sum(g['unsure'] for g in lost))} in all, and a person may have driven then."
        if ct.doubts:
            return UNKNOWN, f"From {_when(merged((d.t_start, d.t_end) for d in ct.doubts), start)}, {ct.doubts[0].words}."
        if f["own"]:
            return (UNKNOWN, "The robot didn't say all the time who was in control.") if f["unknown"] else (OPEN, "The robot reported software the whole time, and its commands don't contradict it.")
        if ct.stick_loose:
            return UNKNOWN, f"The joystick-type messages on {', '.join(sorted({t for _, _, t in ct.stick_loose}))} changed for {fmt_dur(sum(b - a for a, b, _ in ct.stick_loose))}, and the log doesn't show where their numbers went."
        if beat:
            return _beat(ct, start, rep.log.end)
        if ct.wheels and rep.motion and (odd := [x for x in rep.motion.findings if x.code in ("MOTION_UNEXPLAINED", "MOTION_WHILE_STOPPED")]):
            return UNKNOWN, f"No sign of a person was found in its drive commands, but {odd[0].message}."
        return (OPEN, "No sign of a person was found in its drive commands.") if ct.wheels else (UNKNOWN, "It holds nothing that could show a person, or rule one out.")
    if beat and not beat["without"]:
        return NO, f"The arm's motion was worked out in pieces of {beat['seconds']:.2g} s all the way through. Learned software does that, and no recording of a person did so far."
    base = ct.moving or [(start, start + f["total"])]
    held = sum(max(0, min(b, y) - max(a, x)) for a, b in person for x, y in base)
    if person and held >= ALMOST * _size(base) and f["own"] and not sealed and not found:
        return OPEN, f"Its own reports say that a person drove for {fmt_dur(_size(person))} of it. {ADDED.format(what='these reports')}."
    if person and held >= ALMOST * _size(base):
        if any(x[3] == "told" for x in ct.driven):  # whoever claims it may have written that file as well
            return OPEN, f"A person drove for {fmt_dur(_size(person))} of it, if the setup file is right about its topics. The log alone doesn't show it."
        return YES, f"A person {'drove' if f['own'] else 'probably drove'} for {fmt_dur(_size(person))} of it."
    if f["own"] and not f["unknown"] and (not sealed or ct.doubts):
        return UNKNOWN, f"Its own reports say that software drove for {fmt_dur(f['total'] - _size(person))} of it. {ADDED.format(what='these reports')}." if not sealed else f"{ct.doubts[0].words[0].upper()}{ct.doubts[0].words[1:]}."
    if f["own"] and not f["unknown"]:
        return NO, f"The robot reported software for {fmt_dur(f['total'] - _size(person))} of it."
    return UNKNOWN, f"A person was found for {fmt_dur(_size(person))} of {fmt_dur(f['total'])}. The rest could be either." if person else "No person was found, and that is not proof that there was none."


def dataset_fits(d: dict, said: str) -> tuple[str, str]:
    if d.get("error"):
        return UNKNOWN, f"It can't be read: {d['error']}."
    listed = lambda rows: ", ".join(str(r["episode"]) for r in rows[:20]) + (f" and {len(rows) - 20} more" if len(rows) > 20 else "")
    n = d["episode_count"]
    held = [r for r in d["episodes"] if r["person"] > 0.02 * r["frames"]]
    whole, beat = [r for r in d["planned"] if not r["without"]], d["planned"]
    if said == "autonomous":
        if held:
            return NO, f"A person probably moved the arm in {len(held)} of {n} episode(s): {listed(held)}."
        return (OPEN, f"All {n} episode(s) were worked out in pieces, as learned software does it. Somebody can write that into a dataset too.") if len(whole) == n else (UNKNOWN, f"Software shows in {len(beat)} of {n} episode(s), and nothing shows who made the others.")
    if whole:
        return NO, f"Software worked out the motion in {len(whole)} of {n} episode(s): {listed(whole)}."
    full = [r for r in held if r["person"] > 0.9 * r["frames"]]
    return (YES, f"A person probably moved the arm in all {n} episode(s).") if len(full) == n else (UNKNOWN, f"A person's hand shows in {len(held)} of {n} episode(s), and nothing shows who made the others.")


def flight_fits(d: dict, said: str) -> tuple[str, str]:
    if d.get("error"):
        return UNKNOWN, f"It can't be read: {d['error']}."
    p, on = d["plain"], d["motors_on_ns"]
    if d["contradictions"] > 1 or not on:
        return UNKNOWN, p["head"] + "."
    if said == "autonomous":
        if p["person"]:
            return NO, f"It was in a mode that a person flies or drives in from {_when(p['person'], p['start'])}."
        return (OPEN, "The autopilot was in control the whole time.") if not p["unknown"] else (UNKNOWN, "Another computer was in control, or nobody knows who, for a part of it.")
    return (YES, "It was in modes that a person flies or drives in.") if d["person_ns"] >= ALMOST * on else (NO, f"The autopilot was in control for {fmt_dur(d['autopilot_ns'])}.") if d["autopilot_ns"] > (1 - ALMOST) * on else (UNKNOWN, "Another computer was in control, or nobody knows who, for a part of it.")


def words(said: str, verdict: tuple[str, str]) -> str:
    return f"SAID: {SAID[said]}.\n{clean(f'{verdict[0]}. {verdict[1]}')}\n"
