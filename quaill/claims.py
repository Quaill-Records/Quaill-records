"""Somebody's account of who was driving, from outside the log: quaill verify log.mcap --claims account.json

An ordinary robot log has no control reports. If the maker, the operator, an insurer's form or another tool says who
was driving when, that account can still be held against what the log shows: whose commands the motors followed.
The account is checked, never believed: it cannot earn a PASS, only "not contradicted" (PARTIAL) or FAIL.

Three forms:
  JSON   {"claims": [{"from": "0:00", "to": "1:00", "who": "autonomous"}, {"from": "1:00", "to": "1:30", "who": "human", "operator": "op-7"}]}
  CSV    from,to,who,operator      (header line required; operator may be left out)
  JSONL  an event log of control changes (v0.3 layout: session_start / transition / session_end). Its own hash chain is not checked here.
Times: "5:30" or "330" count from the start of the log; ISO-8601 is absolute. who: human, autonomous, nobody, unknown.
"""
from __future__ import annotations

import csv
import io
import json
from dataclasses import dataclass, field
from pathlib import Path

from .findings import NS

WHO = {"human": 4, "autonomous": 1, "nobody": 0, "unknown": None}
# "shared" means person and autonomy at once: nothing in the commands could contradict it
EVENT_STATES = {"ai": "autonomous", "scripted": "autonomous", "human_local": "human", "human_remote": "human", "safety_stop": "nobody", "idle": "nobody", "shared": "unknown", "unknown": "unknown"}


class ClaimsUnreadable(ValueError):
    pass


@dataclass
class Claims:
    path: str
    kind: str
    spans: list[tuple[int, int, str, str | None]] = field(default_factory=list)  # start, end, who, operator


def _iso_ns(s: str) -> int:
    from datetime import datetime

    import re

    m = re.fullmatch(r"([^.]+?)(?:\.(\d+))?(Z|[+-]\d\d:?\d\d)?", s.strip())
    if not m:
        raise ValueError(f"not a time: {s!r}")
    whole, frac, zone = m.groups()
    zone = "+00:00" if zone in (None, "Z") else zone
    return int(datetime.fromisoformat(whole + zone).timestamp()) * NS + int(((frac or "") + "000000000")[:9])


def _event_log(events: list[dict], end: int) -> list[tuple[int, int, str, str | None]]:
    events = [e for e in events if isinstance(e, dict) and e.get("type") in ("session_start", "session_end", "transition")]
    if any(e["type"] == "session_start" and e.get("role") == "station" for e in events):
        raise ClaimsUnreadable("this is an operator station's log; give the robot's own event log")
    robots = {str(e.get("robot_id")) for e in events}
    if len(robots) > 1:
        raise ClaimsUnreadable(f"this event log holds {len(robots)} robots ({', '.join(sorted(robots)[:5])}); give the log of the robot this recording is from")
    groups: dict[str, list[dict]] = {}
    for e in events:  # a session is (robot, session_id); each starts with fresh state
        groups.setdefault(str(e["session_id"]), []).append(e)
    sessions = sorted((sorted(g, key=lambda e: int(e["seq"])) for g in groups.values()), key=lambda g: _iso_ns(g[0]["ts"]))
    out = []
    for i, g in enumerate(sessions):
        stop = min(end, _iso_ns(sessions[i + 1][0]["ts"])) if i + 1 < len(sessions) else end  # a session cut off without its end marker stops where the next begins
        scopes, since, last_who = {}, None, None
        for e in g:
            t = _iso_ns(e["ts"])
            if since is not None and last_who is not None and t > since:
                out.append((since, min(t, stop), *last_who))
            if e["type"] == "session_end":
                since = last_who = None
                break
            if e["type"] == "session_start":
                scopes = {k: (v, None) for k, v in e["initial_states"].items()}
            else:
                scopes[e["scope"]] = (e["state"], e.get("actor_id"))
            kinds = {EVENT_STATES[s] for s, _ in scopes.values()}
            who = kinds.pop() if len(kinds) == 1 else "unknown"  # body parts under different control: no single answer
            since, last_who = t, (who, next((a for _, a in scopes.values() if a), None) if who == "human" else None)
        if since is not None and last_who is not None and stop > since:
            out.append((since, stop, *last_who))
    return [x for x in out if x[1] > x[0]]


def load_claims(path: str, start: int, end: int) -> Claims:
    from .report import parse_time

    try:
        text = Path(path).read_text(encoding="utf-8-sig")
        first = text.lstrip()[:1]
        if first == "{" and '"seq"' in text.split("\n", 1)[0]:
            c = Claims(path, "event log", _event_log([json.loads(x) for x in text.splitlines() if x.strip()], end))
        else:
            rows = json.loads(text)["claims"] if first == "{" else list(csv.DictReader(io.StringIO(text)))
            c = Claims(path, "list of claims")
            for r in rows:
                who = str(r["who"]).strip().lower()
                if who not in WHO:
                    raise ClaimsUnreadable(f"who must be one of {', '.join(WHO)}, not {r['who']!r}")
                c.spans.append((parse_time(str(r["from"]), start), parse_time(str(r["to"]), start), who, (r.get("operator") or "").strip() or None))
    except ClaimsUnreadable:
        raise
    except Exception as e:
        raise ClaimsUnreadable(f"{type(e).__name__}: {e}") from e
    c.spans.sort(key=lambda s: s[:2])
    for a, b in zip(c.spans, c.spans[1:]):
        if b[0] < a[1]:
            raise ClaimsUnreadable("two claims cover the same moment")
    if any(b <= a for a, b, *_ in c.spans):
        raise ClaimsUnreadable("a claim ends before it begins")
    c.spans = [(max(a, start), min(b, end), w, o) for a, b, w, o in c.spans if a < end and b > start]
    if not c.spans:
        raise ClaimsUnreadable("no claim covers any part of this log (check the times)")
    return c
