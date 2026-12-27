"""Damaged copies for the check_*.py suites: flipped bytes, cuts, holes, swapped pieces, absurd lengths. The reader has to answer each one."""
import random, time, tracemalloc

def damaged(b: bytes, r: random.Random) -> bytes:
    b, how = bytearray(b), r.randrange(6)
    at = r.randrange(len(b)) if r.random() < 0.5 else r.randrange(min(len(b), 600))  # half of them where the structure is
    if how == 0:
        for _ in range(r.choice((1, 1, 3, 20))): b[r.randrange(len(b)) if r.random() < 0.5 else at] = r.randrange(256)
    elif how == 1: del b[at:]
    elif how == 2: del b[at : at + r.choice((1, 4, 100, 5000))]
    elif how == 3: b[at:at] = r.randbytes(r.choice((1, 8, 300)))
    elif how == 4: b[at : at + 8] = r.choice((b"\xff" * 8, b"\x7f" + b"\xff" * 7, b"\0" * 8, (1 << 40).to_bytes(8, "little"), b"\xff\xff\xff\x7f\0\0\0\0"))
    else:
        k = r.randrange(len(b)); b[at : at + 64] = b[k : k + 64]
    return bytes(b)

def fuzz(read, write, n, seed=5):
    """write(random) damages something and gives the path. Returns (crashes, slowest s, most MB, {result: how often})"""
    r, crashes, slow, seen = random.Random(seed), [], 0.0, {}
    tracemalloc.start()
    for i in range(n):
        path, t = write(r), time.perf_counter()
        try:
            d = read(path)
            k = "read" if d["actions"] and not d["broken"] else "read, part left out" if d["actions"] else "left out" if d["broken"] else "nothing found"
            assert len(d["actions"]) == len(d["states"]) == len(d["episodes"]) == len(d["said"]) and len(d["names"]) == len(d["more"])
        except Exception as e:
            crashes.append(f"{i}: {type(e).__name__}: {e}"); k = "CRASH"
        seen[k] = seen.get(k, 0) + 1; slow = max(slow, time.perf_counter() - t)
    peak = tracemalloc.get_traced_memory()[1] / 1e6; tracemalloc.stop()
    return crashes, round(slow, 2), round(peak), seen

def answer(d, path):
    """what quaill says about a dataset that a reader has read"""
    from types import SimpleNamespace
    from quaill.lerobot import _from_files
    return _from_files(str(path), SimpleNamespace(read=lambda _: d))
