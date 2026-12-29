"""Text and JSON rendering of a Report. Facts only; the wording never judges."""
from __future__ import annotations

import json
import re
from datetime import datetime, timezone
from pathlib import Path

from .checks.owncmd import hint
from .engine import Report
from .findings import NS, clean, fmt_abs, fmt_dur, fmt_rel
from .mcapio import CHAIN_TOPIC


def parse_time(s: str, start_ns: int) -> int:
    """'5:30', '0:05:30', '330', '330.5' are relative to the log start; ISO-8601 is absolute."""
    s = s.strip()
    if re.fullmatch(r"\d+(\.\d+)?", s):
        return start_ns + int(float(s) * NS)
    m = re.fullmatch(r"(?:(\d+):)?(\d{1,2}):(\d{1,2}(?:\.\d+)?)", s)
    if m:
        h = int(m.group(1) or 0)
        return start_ns + int((h * 3600 + int(m.group(2)) * 60 + float(m.group(3))) * NS)
    try:
        dt = datetime.fromisoformat(s.replace("Z", "+00:00"))
    except ValueError:
        raise ValueError(f"{s!r} is no time that this program reads. Write 5:30 or 330 (minutes and seconds, or seconds, from the start of the log), or 2026-10-23T18:05:30Z") from None
    if dt.tzinfo is None:
        dt = dt.replace(tzinfo=timezone.utc)
    return int(dt.timestamp() * NS)


def _size(n: int) -> str:
    for unit in ("B", "KB", "MB", "GB"):
        if n < 1024 or unit == "GB":
            return f"{n:.0f} {unit}" if unit == "B" else f"{n:.1f} {unit}"
        n /= 1024
    return f"{n:.1f} GB"


def _text(lines: list[str]) -> str:
    return "\n".join(map(clean, lines))


def unchecked(rep: Report) -> str:
    """which of the main questions this log left open, in words, or nothing"""
    g = rep.grades()
    return " and ".join(k.split()[1] for k in ("L1 integrity", "L2 control") if g.get(k) == "NOT ASSESSABLE")


def render_text(rep: Report) -> str:
    L: list[str] = []
    prof = rep.profile
    prof_label = f"{prof['name']} v{prof.get('version', '?')} ({prof.get('status', '')})" if prof else "built-in checks only"
    L.append(f"Quaill Records v{rep.tool_version}   checks against: {prof_label}")
    L.append(f"file     {rep.path}")
    if rep.error:
        L.append(f"result   UNREADABLE (exit 2): {rep.error}")
        return _text(L)
    log = rep.log
    assert log is not None
    L.append(f"kind     {log.kind}")
    L.append(f"sha256   {log.sha256}" + (f"  (over {len(log.files)} files)" if len(log.files) > 1 else ""))
    L.append(f"witness  {rep.witness_path or 'none supplied'}" + ("  (found next to the log: the log holder's word, not an outside witness)" if rep.witness_from_log else ""))
    L.append(f"pubkey   {rep.pubkey_path or 'none supplied (signatures checked against the key announced in the bag, if any)'}" + ("  (found next to the log: the log holder's word, not a trusted key)" if rep.pubkey_from_log else ""))
    if rep.setup:
        L.append(f"setup    {rep.setup.words()}")
    if rep.tsa_cert_path:
        L.append(f"tsa cert {rep.tsa_cert_path}")
    chans = len(log.topic_counts)
    L.append(f"span     {fmt_abs(log.start)} -> {fmt_abs(log.end)}  ({fmt_dur(log.end - log.start)}), {chans} channels, {len(log.messages):,} messages" + (f", recorder: {log.library}" if log.library else ""))
    L.append("")

    g = rep.grades()
    notes = {}
    c = rep.chain
    if c and c.present:
        if c.truncated:
            notes["L1 integrity"] = "end of log cut off (per witness)"
        elif c.witness_present and c.witness_from_log:
            notes["L1 integrity"] = f"chain of {len(c.links):,} links, witness came with the log (not an outside witness)"
        elif c.witness_present:
            notes["L1 integrity"] = f"chain of {len(c.links):,} links, " + ("witnessed to the end" if c.complete_per_witness else f"witnessed through {fmt_rel(c.witnessed_through_time, log.start) if c.witnessed_through_time else '?'}")
        else:
            notes["L1 integrity"] = f"chain of {len(c.links):,} links, no outside witness"
        if c.open_points:
            notes["L1 integrity"] += "; " + "; ".join(c.open_points)
    ct = rep.control
    if ct and ct.present:
        notes["L2 control"] = f"{len(ct.handovers)} handover(s)"
    cp = rep.completeness
    if cp:
        n_un = sum(1 for x in cp.gaps if not x.explained)
        notes["L2 completeness"] = f"{len(cp.gaps)} gap(s), {n_un} unexplained, ending {cp.ending}"
    pr = rep.profile_result
    if pr:
        present = sum(1 for i in pr.items if i["present"] and not i["missing_fields"])
        notes["profile"] = f"{pr.name}: {present}/{len(pr.items)} items present with all fields"
    for k, v in g.items():
        L.append(f"  {k:<17}{v:<16}{notes.get(k, '')}")
    L.append("")

    if ct and ct.present:
        L.append("WHO WAS IN CONTROL")
        if c and c.present and any(f.severity == "fail" for f in c.findings):
            L.append("  (integrity check FAILED: this timeline is what the file says now, not necessarily what was recorded)")
        for s in ct.segments:
            who = s.mode_name if s.mode is not None else "UNKNOWN"
            op = f"operator {s.operator_ref}" if s.operator_ref else ""
            reason = f"({s.reason})" if s.reason else ""
            L.append(f"  {fmt_rel(s.t_start, log.start)} - {fmt_rel(s.t_end, log.start)}   {who:<22} {op:<20} {reason}".rstrip())
        if ct.handovers:
            L.append("  handovers: " + "; ".join(f"{fmt_rel(h['t'], log.start)} {h['from']} -> {h['to']}" for h in ct.handovers))
        L.append("")

    if cp and cp.sessions:
        L.append("SESSIONS")
        for e in cp.sessions:
            extra = f"software {e['software_version']}" if e.get("software_version") else ""
            if e.get("note"):
                extra = (extra + "  " if extra else "") + f"note: {e['note']}"
            L.append(f"  {fmt_rel(e['t'], log.start)}  {e['event']:<15} {e.get('session_id') or '':<8} {extra}".rstrip())
        L.append("")

    if cp:
        L.append("GAPS")
        if not cp.gaps:
            L.append("  none")
        for x in cp.gaps:
            L.append(f"  {fmt_rel(x.t_start, log.start)} - {fmt_rel(x.t_end, log.start)}  ({fmt_dur(x.t_end - x.t_start)})  " + (f"explained: {x.explanation}" if x.explained else "UNEXPLAINED"))
        L.append("")

    if pr and pr.items:
        mapped = bool(rep.profile and rep.profile.get("mapping_applied"))
        L.append(f"PROFILE ITEMS  ({pr.name}" + (", mapped onto this fleet's topics)" if mapped else ")"))
        for i in pr.items:
            if not i["present"]:
                status = "MISSING"
            elif i.get("undecodable"):
                status = f"present ({i['messages']:,} msgs) but not decodable; fields unchecked"
            elif i.get("not_applicable"):
                status = "not applicable in this log (no matching messages)"
            elif i["missing_fields"]:
                status = "fields missing: " + ", ".join(i["missing_fields"])
            else:
                status = f"present ({i['messages']:,} msgs)"
            L.append(f"  {i.get('id') or '':<4} {(i.get('name') or '')[:52]:<52} {status}" + (f"  [{i.get('topic')}]" if mapped else ""))
        L.append("")

    fs = rep.findings
    L.append(f"FINDINGS  ({rep.count('fail')} fail, {rep.count('warn')} warn, {rep.count('info')} info)")
    order = {"fail": 0, "warn": 1, "info": 2}
    for f in sorted(fs, key=lambda f: (order[f.severity], f.t_start if f.t_start is not None else float("inf"))):
        when = ""
        if f.t_start is not None:
            when = fmt_rel(f.t_start, log.start)
            if f.t_end is not None and f.t_end != f.t_start:
                when += f"-{fmt_rel(f.t_end, log.start)}"
        L.append(f"  {f.severity:<5} {f.code:<24} {when:<16} {f.message}")
    if not fs:
        L.append("  none")
    L.append("")
    verdict = {0: "MEETS CHECKS", 1: "DOES NOT MEET CHECKS", 2: "UNREADABLE"}[rep.exit_code]
    if rep.exit_code == 0 and (rest := unchecked(rep)):  # "meets checks" would read as an answer to these
        verdict = f"NOTHING FAILED, but {rest} could not be checked"
    if rep.exit_code == 0 and any(f.code == "SETUP_LEFT_OUT" for f in rep.format_findings):
        verdict += ", IF THE SETUP FILE IS RIGHT"
    L.append(f"result   {verdict} (exit {rep.exit_code})")
    if prof and not any(t.startswith("/quaill/") for t in log.topic_counts) and prof["name"] == "quaill-control":
        L.append("note     this is an ordinary log without Quaill Records' own topics, so those items cannot be there. To see when a person was driving: quaill drove <log>")
    return _text(L)


def render_json(rep: Report) -> dict:
    d = {"tool": "quaill-records", "version": rep.tool_version, "file": rep.path, "exit_code": rep.exit_code, "grades": rep.grades(), "error": rep.error}
    if rep.error or rep.log is None:
        return d
    log = rep.log
    d.update(
        {
            "sha256": log.sha256,
            "size": log.size,
            "kind": log.kind,
            "files": [{"path": f, "sha256": s, "size": n} for f, s, n in log.files],
            "recorder": log.library,
            "witness": rep.witness_path,
            "pubkey": rep.pubkey_path,
            "witness_from_log": rep.witness_from_log,
            "pubkey_from_log": rep.pubkey_from_log,
            "profile": {"name": rep.profile["name"], "version": rep.profile.get("version")} if rep.profile else None,
            "start": fmt_abs(log.start),
            "end": fmt_abs(log.end),
            "start_ns": log.start,
            "end_ns": log.end,
            "channels": dict(sorted(log.topic_counts.items())),
            "message_count": len(log.messages),
            "control": {
                "present": bool(rep.control and rep.control.present),
                "segments": [s.to_dict() for s in rep.control.segments] if rep.control else [],
                "handovers": rep.control.handovers if rep.control else [],
            },
            "sessions": rep.completeness.sessions if rep.completeness else [],
            "gaps": [x.to_dict() for x in rep.completeness.gaps] if rep.completeness else [],
            "ending": rep.completeness.ending if rep.completeness else None,
            "chain": {
                "present": bool(rep.chain and rep.chain.present),
                "links": len(rep.chain.links) if rep.chain else 0,
                "last_seq": rep.chain.last_seq if rep.chain else None,
                "last_link": rep.chain.last_link if rep.chain else None,
                "witness_present": bool(rep.chain and rep.chain.witness_present),
                "witnessed_through_seq": rep.chain.witnessed_through_seq if rep.chain else None,
                "truncated": bool(rep.chain and rep.chain.truncated),
                "open_points": rep.chain.open_points if rep.chain else [],
                "receipts": rep.chain.receipts if rep.chain else [],
            },
            "tsa_cert": rep.tsa_cert_path,
            **({"setup": rep.setup.to_dict()} if rep.setup else {}),
            "profile_items": rep.profile_result.items if rep.profile_result else [],
            "findings": [f.to_dict() for f in rep.findings],
        }
    )
    return d


DROVE_WHY = {
    "stick": "commands made by the joystick on {stick}",
    "shared": "commands of the robot and the joystick on {stick} added together",
    "steps": "speeds spaced like the positions of a gamepad's stick; that joystick is not in this log",
    "told": "commands on a topic that only a person steers with, by the setup file",
    "arm": "the robot copied a second arm, {stick}, that somebody was probably moving",
}
JOIN_NS = 2_000_000_000


SETUP = ("SETUP_NOT_IN_LOG", "SETUP_NOT_USED", "SETUP_LEFT_OUT")
STATED = ("FILE_NOT_FINALIZED", "MESSAGES_TAKEN_OUT", "PIECE_CUT_OUT", "PIECE_MAY_BE_GONE", "CLOCK_WAS_SET", "STAMPS_STEP_AHEAD", "DROVE_ON", "READINGS_COPIED", "MOVEMENT_DISAGREES", "PROBABLY_SIMULATED", "NUMBERS_MISSING", "DATABASE_HAD_MORE", "NOT_IN_ITS_OWN_LIST", "COUNTS_DIFFER", "WRITTEN_BY_A_SCRIPT")


def drove_rows(rep: Report) -> list[tuple[int, int, str, str, str]]:
    """The stretches in which a person seems to have driven, joined where they are less than 2 s apart."""
    out: list[tuple[int, int, str, str, str]] = []
    for a, b, topic, why, stick in sorted(rep.control.driven if rep.control else []):
        if out and a - out[-1][1] <= JOIN_NS:
            x = out[-1]
            out[-1] = (x[0], max(x[1], b), *x[2:])
        else:
            out.append((a, b, topic, why, stick))
    return out


def drove_numbers(rep: Report) -> dict | None:
    """How much of the driving a person did, as far as the commands show it. None when the log doesn't show when the robot was being driven, or
    says itself who was in control: then `verify` answers, and a count from the commands alone would contradict it."""
    if rep.control and rep.control.present:
        return None
    moving = rep.control.moving if rep.control else []
    total = sum(b - a for a, b in moving)
    if not total:
        return None
    rows = drove_rows(rep)
    hand = sum(max(0, min(b, y) - max(a, x)) for a, b, *_ in rows for x, y in moving)
    longest = 0
    edges = [(None, moving[0][0])] + [(a, b) for a, b, *_ in rows] + [(moving[-1][1], None)]
    for (_, a), (b, _) in zip(edges, edges[1:]):
        longest = max(longest, sum(max(0, min(b, y) - max(a, x)) for x, y in moving))
    return {"driving_ns": total, "person_ns": hand, "takeovers": len(rows), "longest_without_person_ns": longest}


def number_lines(n: dict) -> list[str]:
    if not n["takeovers"]:
        return [f"  driving time          {fmt_dur(n['driving_ns'])}", "  by a person           none found (not the same as none)"]
    hours = n["driving_ns"] / 3.6e12
    rate = f", {n['takeovers'] / hours:.1f} per hour of driving" if hours >= 1 / 6 else ""  # a rate from a few minutes says little
    return [
        f"  driving time          {fmt_dur(n['driving_ns'])}",
        f"  by a person           {fmt_dur(n['person_ns'])} ({100 * n['person_ns'] / n['driving_ns']:.1f}%)",
        f"  times a person drove  {n['takeovers']}{rate}",
        f"  longest without one   {fmt_dur(n['longest_without_person_ns'])} of driving",
    ]


def drove_total(reps: list[Report]) -> dict:
    """The same numbers over several logs. Logs that can't give them are counted, not hidden."""
    parts = [n for r in reps if (n := None if r.error else drove_numbers(r))]
    out = {k: sum(p[k] for p in parts) for k in ("driving_ns", "person_ns", "takeovers")}
    return {**out, "longest_without_person_ns": max((p["longest_without_person_ns"] for p in parts), default=0), "logs": len(reps), "logs_counted": len(parts)}


def render_drove_total(reps: list[Report]) -> str:
    t = drove_total(reps)
    L = [f"ALL LOGS: {t['logs_counted']} of {t['logs']} counted"]
    if t["logs_counted"] < t["logs"]:
        L.append("  Not counted: logs that can't be read, that carry their own control reports, or that don't show when the robot was being driven.")
    if t["driving_ns"]:
        L += number_lines(t)
        L.append("  Only what these logs show. Logs that were left out, and driving the checker can't see, are not in here.")
    return _text(L)


def drove_json(rep: Report) -> dict:
    if rep.error or rep.log is None:
        return {"log": rep.path, "error": rep.error}
    log = rep.log
    return {
        "log": rep.path,
        "sha256": log.sha256,
        "start_ns": log.start,
        "end_ns": log.end,
        **({"setup": rep.setup.to_dict()} if rep.setup else {}),
        "control_reports": bool(rep.control and rep.control.present),
        "person_driving": None if rep.control and rep.control.present else [{"start_ns": a, "end_ns": b, "commands": topic, "evidence": why, "joystick": stick or None} for a, b, topic, why, stick in drove_rows(rep)],
        "numbers": drove_numbers(rep),
        "planned_in_steps": rep.control.planned if rep.control else [],
        "facts": [{"code": f.code, "message": f.message} for f in [*(f for f in rep.format_findings if f.code in (*STATED, *SETUP)), *(rep.control.findings if rep.control else [])] if f.code != "CONTROL_ABSENT"],
    }


def _own(rep: Report) -> list[str]:
    """the answer for a log with its own control reports: the same one that the web page gives (quaill/plain.py)"""
    from .plain import facts

    d = facts(rep)
    p = Path(rep.path)
    beside = any(x.exists() for x in (p.with_name(p.name + ".witness.json"), p / "witness.json", p / "witness"))
    L = [f"{d['head'].upper()}.", d["sub"], *(["A witness file lies next to this log and was NOT compared here. Only that can show whether the end was cut off or the whole log was made again: quaill verify <log>"] if beside else []),
         *([d["split"]] if d["split"] else []), ""]
    if d["person"]:
        L += ["A person, by the robot's own reports or by its commands:"] + [f"  {fmt_rel(a, d['start'])} - {fmt_rel(b, d['start'])}" for a, b in d["person"][:12]] + ([f"  and {len(d['person']) - 12} more"] if len(d["person"]) > 12 else []) + [""]
    for i, (asked, answer, why) in enumerate(d["rows"]):
        if i or answer != "No change found":  # the first is about the seal, and this command didn't look for a witness file
            L.append(f"{asked} {answer}. {why}".rstrip())
    return L + ["", "Seals, witness files and every finding: quaill verify <log>"]


def _contents(log) -> list[str]:
    """what a log holds that can't show who was driving"""
    kinds = {m.topic: (m.schema_name or "").rsplit("/", 1)[-1] for m in log.messages}
    most = log.topic_counts.most_common()
    if not most:
        return ["There are no messages in it."]
    wide = min(48, max(len(t) for t, _ in most[:6]))
    return [f"What is in it, {len(most)} topic{'s' if len(most) > 1 else ''}:", *(f"  {t:<{wide}}  {n:>9,}  {kinds.get(t, '')}".rstrip() for t, n in most[:6]), *([f"  and {len(most) - 6} more"] if len(most) > 6 else []),
            "What would settle it: a recording that also has the drive commands on their way to the motors, and the joystick's own messages."]


def render_drove(rep: Report) -> str:
    if rep.error or rep.log is None:
        return clean(f"UNREADABLE: {rep.error}")
    log, ct = rep.log, rep.control
    L = [f"{rep.path}   {fmt_dur(log.end - log.start)}", *([rep.setup.words()] if rep.setup else []), *(f"{f.message[0].upper()}{f.message[1:]}." for f in rep.format_findings if f.code in SETUP), ""]
    if ct and ct.present:
        for f in rep.format_findings:
            if f.code in STATED and f.severity == "fail":
                L += [f"THIS LOG WAS CHANGED. {f.message[0].upper()}{f.message[1:]}.", ""]
        L += _own(rep)
        return _text(L)
    rows = drove_rows(rep)
    if rows:
        L.append(f"A PERSON WAS PROBABLY DRIVING in {len(rows)} stretch{'es' if len(rows) > 1 else ''}, {fmt_dur(sum(b - a for a, b, *_ in rows))} in all:")
        for a, b, topic, why, stick in rows:
            L.append(f"  {fmt_rel(a, log.start)} - {fmt_rel(b, log.start)}   {topic}: {DROVE_WHY[why].format(stick=stick)}")
        if any(why in ("stick", "shared") for *_, why, _ in rows):
            L.append("That goes by joystick-type messages. Software can send them too, and in a log that wasn't sealed they can be added later.")
        L += ["", "Outside these stretches nothing here shows a person driving. That is not proof the robot drove itself."]
    elif ct and ct.doubts:
        L.append("CAN'T TELL whether a person was driving. Something looks like it, and there is another explanation:")
        L += [f"  {f.message[0].upper()}{f.message[1:]}." for f in ct.findings if f.code == "DRIVER_UNCLEAR"]
    elif ct and ct.stick_loose:
        L.append(f"CAN'T TELL. The joystick-type messages on {', '.join(sorted({t for _, _, t in ct.stick_loose}))} changed for {fmt_dur(sum(b - a for a, b, _ in ct.stick_loose))}, and this log has no drive command that could be matched to them. If they came from a joystick and reached the motors, a person was driving then:")
        L += [f"  {fmt_rel(a, log.start)} - {fmt_rel(b, log.start)}" for a, b, _ in ct.stick_loose[:12]] + ([f"  and {len(ct.stick_loose) - 12} more"] if len(ct.stick_loose) > 12 else [])
    elif ct and ct.planned and not ct.wheels:
        p = ct.planned[0]
        L.append(f"SOFTWARE PROBABLY MOVED THE ARM. The motion on {p['topic']} jolts every {p['steps']} messages ({p['seconds']:.2g} s), over and over: it was worked out in pieces of that length. Many learned policies do that, and no recording of a person did so far.")
        if p["without"]:
            L.append("The beat is missing here. A person may have taken over, or the arm stood still, or something else moved it:")
            L += [f"  {fmt_rel(a, log.start)} - {fmt_rel(b, log.start)}" for a, b in p["without"][:12]] + ([f"  and {len(p['without']) - 12} more"] if len(p["without"]) > 12 else [])
        if bare := [t for t in ct.arms if t not in {x["topic"] for x in ct.planned}]:
            L.append(f"No such mark is on {', '.join(bare[:4])}{f' and {len(bare) - 4} more' if len(bare) > 4 else ''}: that may only repeat or measure the same motion, or something else moved it.")
        L.append("It can be put into a file on purpose, and it doesn't show who started the software.")
    elif ct and ct.arms and not ct.wheels:
        L.append("CAN'T TELL. This log has moving joints and no drive commands. A person moving an arm is recognized in one way only: a second, measured arm that the robot copied. None was found.")
        L.append("A person with a SpaceMouse, a VR controller, a teach pendant, or a second arm that wasn't recorded would look the same as software.")
    elif ct and not ct.wheels:
        L.append("CAN'T TELL. This log has no drive commands of a kind that this tool reads, so there is nothing in it that could show who was driving.")
        if own := hint(log):
            L.append(own)
        L += _contents(log)
    else:
        L.append(f"NO SIGN OF A PERSON DRIVING was found in the commands{', IF THE SETUP FILE IS RIGHT' if any(f.code == 'SETUP_LEFT_OUT' for f in rep.format_findings) else ''}. That is not proof the robot drove itself.")
    if ct and ct.arms and ct.wheels and not any(why == "arm" for *_, why, _ in rows):
        L.append("This is about its driving only. The log also has a moving arm, and who moved that can't be told.")
    numbers = drove_numbers(rep)
    if numbers:
        L += ["", "In numbers, as far as the commands show:", *number_lines(numbers), ""]
    L.append("Not visible: keyboards pressed a few times, an unrecorded joystick whose commands were rounded, smoothed in an unusual way or got noise added, commands that were never recorded.")
    rest = [f for f in rep.format_findings if f.code in STATED] + [f for f in (ct.findings if ct else []) if f.code in ("COMMAND_SOURCES", "STICK_REPEATS") or f.code == "DRIVER_UNCLEAR" and rows] + [f for f in (rep.sources.findings if rep.sources else []) if f.code != "SOURCE" or len(rep.sources.programs) <= 12] + [f for f in (rep.motion.findings if rep.motion else []) if f.code in ("MOTION_UNEXPLAINED", "MOTION_WHILE_STOPPED") or f.code == "MOTION_NOT_COMPARABLE" and not any(x.code == "MOTION_WHILE_STOPPED" for x in rep.motion.findings)]
    hurt = [f for f in rest if f.severity == "fail" and f.code in STATED]
    if hurt:  # whatever the commands say, a part of them is gone
        L[1:1] = ["", "THIS LOG WAS CHANGED. " + " ".join(f"{f.message[0].upper()}{f.message[1:]}." for f in hurt), "So what follows is only about what is left in it."]
        rest = [f for f in rest if f not in hurt]
    maybe = [f for f in rest if f.code in ("PIECE_MAY_BE_GONE", "STAMPS_STEP_AHEAD", "DROVE_ON")]
    if maybe and not hurt:  # nobody should have to scroll for it
        L[1:1] = ["", ("MESSAGES MAY BE MISSING FROM THIS LOG. " if all(f.code == "PIECE_MAY_BE_GONE" for f in maybe) else "A PIECE MAY HAVE BEEN CUT OUT OF THIS LOG. ") + " ".join(f"{f.message[0].upper()}{f.message[1:]}." for f in maybe), "What follows is only about what is left in it."]
        rest = [f for f in rest if f not in maybe]
    twice = [f for f in rest if f.code == "READINGS_COPIED"]
    if twice:
        L[1:1] = ["", "PART OF THIS LOG'S SENSOR DATA IS A COPY OF ANOTHER PART. " + " ".join(f"{f.message}." for f in twice)]
        rest = [f for f in rest if f not in twice]
    if rest:
        L += ["", "Also worth a look:"]
        L += [f"  {fmt_rel(f.t_start, log.start) + ('-' + fmt_rel(f.t_end, log.start) if f.t_end != f.t_start else '') + '  ' if f.t_start is not None and f.t_end is not None else ''}{f.message}" for f in rest[:12]]
    L += ["", "This works from patterns in the commands and can be wrong. Software that publishes joystick messages looks like a person."]
    return _text(L)


def render_who(rep: Report, at: str) -> str:
    if rep.error or rep.log is None:
        return clean(f"UNREADABLE: {rep.error}")
    log = rep.log
    t = parse_time(at, log.start)
    ct = rep.control
    rel = fmt_rel(t, log.start)
    if not ct or not ct.present:
        return f"{rel}: no control reports in this log; who was in control cannot be determined. 'quaill drove' looks at the commands instead"
    if t < log.start or t > log.end:
        return f"{rel} is outside the log ({fmt_rel(log.start, log.start)} - {fmt_rel(log.end, log.start)})"
    s = ct.who_at(t)
    if s is None:
        return f"{rel}: no control report covers this time"
    lines = []
    if s.mode is None:
        last_known = next((x for x in reversed(ct.segments) if x.t_end <= s.t_start and x.mode is not None), None)
        lines.append(f"{rel}: UNKNOWN. Control reports stopped at {fmt_rel(s.t_start, log.start)} while the robot kept logging.")
        if last_known:
            lines.append(f"  Last known: {last_known.mode_name}" + (f", operator {last_known.operator_ref}" if last_known.operator_ref else "") + f", reported {fmt_rel(last_known.t_start, log.start)} - {fmt_rel(last_known.t_end, log.start)}.")
    else:
        who = {"human": "a HUMAN", "autonomous": "the AUTONOMOUS system", "nobody": "NOBODY (" + s.mode_name + ")"}[s.who]
        lines.append(f"{rel}: {who} was in control" + (f" (operator {s.operator_ref})" if s.operator_ref else "") + f", mode {s.mode_name}, from {fmt_rel(s.t_start, log.start)} to {fmt_rel(s.t_end, log.start)}.")
        before = [h for h in ct.handovers if h["t"] <= t]
        after = [h for h in ct.handovers if h["t"] > t]
        if before:
            h = before[-1]
            lines.append(f"  Previous handover: {fmt_rel(h['t'], log.start)} {h['from']} -> {h['to']}" + (f" ({h['reason']})" if h.get("reason") else ""))
        if after:
            h = after[0]
            lines.append(f"  Next handover:     {fmt_rel(h['t'], log.start)} {h['from']} -> {h['to']}" + (f" ({h['reason']})" if h.get("reason") else ""))
        if s.chained is False:
            lines.append("  Caution: the control report behind this answer has no chain link although this log has a chain: it was added after recording, or written while the chain node was down. Do not rely on it alone.")
    c = rep.chain
    if c and c.present:
        if any(f.severity == "fail" for f in c.findings):
            lines.append("  Integrity: the chain or witness check FAILED for this log; see the full report before relying on this answer.")
        elif c.witness_present and c.witness_from_log:
            lines.append("  Integrity: chain intact; the only witness came with the log, so a cut end cannot be ruled out.")
        elif c.witness_present and c.witnessed_through_time is not None and t <= c.witnessed_through_time:
            lines.append("  Integrity: chain intact and witnessed through this time.")
        elif c.witness_present:
            lines.append("  Integrity: chain intact, but no outside witness has seen this part of the log yet.")
        else:
            lines.append("  Integrity: chain intact; no outside witness supplied.")
    else:
        lines.append("  Integrity: no chain in this log; edits cannot be ruled out.")
    return _text(lines)
