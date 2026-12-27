"""Was a piece of this log copied over another one?

A motion sensor is noisy down to its last digits, so it doesn't give the same run of readings twice. Where a run does come back, reading for
reading, a copy was put there: over a push, a crash, or a hole. That needs no second witness and no seal, only the readings.

How surely depends on the sensor. A coarse one on a robot that stands still has only a few different readings, and gives the same few in a row
by chance. So each reading counts by how rare it is around there, and the run has to be far too rare for a log of that length.

Copies with noise added aren't looked for: motors shake a drone so evenly that honest readings come just as near to each other.
"""
from __future__ import annotations

import math
from collections import Counter

RUN = 8  # so many readings in a row
KINDS = 6  # of them so many different ones: a sensor that is stuck repeats itself honestly
AROUND = 128  # readings before and after, in which it is counted how often one comes
SURE = 20  # bits beyond what chance needs in a log of this length: one in a million
PARTS = ((0, 1, 2), (3, 4, 5))  # turning and acceleration, each by itself: somebody may copy only one of them


def _runs(times: list, v: list[tuple]) -> list[tuple[int, int, int]]:
    """[(where, the same as from where, how many)]"""
    seen: dict = {}
    out = []
    i, n = 0, len(v)
    need = 2 * math.log2(max(n, 2)) + SURE
    while i + RUN <= n:
        w = tuple(v[i : i + RUN])
        j = seen.setdefault(w, i)
        # the same time as well is a block that the recorder wrote twice, and nothing was put in the place of anything
        if i - j < RUN or times[i] == times[j] or len(set(w)) < KINDS:
            i += 1
            continue
        k = RUN
        while k < 64 and i + k < n and j + k < i and v[i + k] == v[j + k]:
            k += 1
        a, b = max(0, i - AROUND), min(n, i + AROUND)
        often = Counter(v[a:b])
        if sum(math.log2((b - a) / often[x]) for x in v[i : i + min(k, b - i)]) < need:
            i += 1
            continue
        while i + k < n and j + k < i and v[i + k] == v[j + k]:
            k += 1
        out.append((i, j, k))
        i += k
    return out


def pasted(rows: list[tuple]) -> list[dict]:
    """rows: [(time, turning x, y, z, acceleration x, y, z)] of one sensor, or only the first three. For each run that is there a second time:
    {"from", "to", "first_from", "first_to", "readings", "what"}"""
    rows = [r for r in rows if None not in r]
    if not rows:
        return []
    times = [r[0] for r in rows]
    found = []
    for part, what in zip(PARTS, ("turning", "acceleration")):
        if part[-1] + 1 < len(rows[0]):
            found += [(*x, what) for x in _runs(times, [tuple(r[c + 1] for c in part) for r in rows])]
    out: list[dict] = []
    kept: list[tuple] = []
    for i, j, k, what in sorted(found, key=lambda x: -x[2]):
        same = next((n for n, (a, b, m, _) in enumerate(kept) if i < a + m and a < i + k), None)
        if same is None:
            kept.append((i, j, k, what))
        elif what != kept[same][3] and i - j == kept[same][0] - kept[same][1]:
            kept[same] = (*kept[same][:3], "motion")
    for i, j, k, what in sorted(kept):
        out.append({"from": times[i], "to": times[i + k - 1], "first_from": times[j], "first_to": times[j + k - 1], "readings": k, "what": what})
    return out


def in_words(found: list[dict], at) -> str:
    x = max(found, key=lambda x: x["readings"])
    return (f"{x['what']} readings from {at(x['from'])} to {at(x['to'])} are the same, digit by digit, as those from {at(x['first_from'])} to {at(x['first_to'])}: {x['readings']:,} in a row."
            + (f" And there are {len(found) - 1} more such places." if len(found) > 2 else " And there is one more such place." if len(found) == 2 else ""))


def reported(found: list[dict], rows: list, at, head: str, sub: str) -> tuple[str, str]:
    """puts copies into a flight report: the new headline and the line below it; rows are changed in place"""
    if not found:
        return head, sub
    text = "The sensor's " + in_words(found, at) + " A real sensor is too noisy to do that; a simulator without noise can."
    for i, (q, a, why) in enumerate(rows):
        if q.startswith("Was the log changed"):
            rows[i] = (q, a if a.startswith("Yes") else "Yes, probably", f"{text} {why}")
    return "A piece of this log is probably a copy of another", f"{text} {head}. {sub}"
