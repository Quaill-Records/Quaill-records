"""Finding records and time formatting shared by every check."""
from __future__ import annotations

import re
from dataclasses import asdict, dataclass
from datetime import datetime, timezone

NS = 1_000_000_000


@dataclass
class Finding:
    code: str
    level: str  # "L0" format, "L1" integrity, "L2" control/completeness, "P" profile
    severity: str  # "fail" | "warn" | "info"
    message: str
    t_start: int | None = None  # absolute log time, ns
    t_end: int | None = None

    def to_dict(self) -> dict:
        return asdict(self)


# line ends, terminal commands, and the marks that turn the direction of writing around
_UNSEEN = re.compile("[\x00-\x1f\x7f-\x9f\u061c\u200b\u200e\u200f\u2028-\u202e\u2060-\u2069\ufeff\ud800-\udfff\U000e0000-\U000e007f]")
LONGEST = 4000  # characters in a line of a report; the longest line of a real one so far has about 600


def clean(line: str) -> str:
    """One line of a report. Names and notes in it come from the log, and whoever made the log could otherwise begin new lines with
    them, such as a false result, or hide the ones that follow. Such characters are shown, not obeyed."""
    line = _UNSEEN.sub(lambda m: m[0].encode("unicode_escape", "surrogatepass").decode(), line)
    line = re.sub("[\\s\u2800\u3164\uffa0\u115f\u1160]{40,}", lambda m: f" [{len(m[0])} spaces] ", line)  # these would push the rest onto a line of its own
    return line if len(line) <= LONGEST else f"{line[:LONGEST]} ... ({len(line) - LONGEST} more characters)"


def fmt_rel(t_ns: int | None, start_ns: int) -> str:
    """mm:ss (or h:mm:ss) relative to the start of the log."""
    if t_ns is None:
        return "-"
    s = (t_ns - start_ns) / NS
    sign = "-" if s < 0 else ""
    s = abs(s)
    h, rem = divmod(int(s), 3600)
    m, sec = divmod(rem, 60)
    frac = s - int(s)
    secs = f"{sec:02d}" if frac < 0.05 else f"{sec + frac:05.2f}"
    return f"{sign}{h}:{m:02d}:{secs}" if h else f"{sign}{m:02d}:{secs}"


def fmt_abs(t_ns: int | None) -> str:
    if t_ns is None:
        return "-"
    try:
        dt = datetime.fromtimestamp(t_ns / NS, tz=timezone.utc)
    except (OverflowError, OSError, ValueError):  # a time in no year that has a name
        return f"{t_ns / NS:.0f} s after 1970"
    return dt.strftime("%Y-%m-%dT%H:%M:%S.") + f"{(t_ns % NS) // 1_000_000:03d}Z"


def fmt_dur(ns: int) -> str:
    s = ns / NS
    if s < 60:
        return f"{s:.1f} s"
    m, sec = divmod(int(round(s)), 60)
    return f"{m} min {sec:02d} s"
