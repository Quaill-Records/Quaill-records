"""Fourth forgery pass: files that come WITH the log. A witness file or a public key found next to the log
was handed over by whoever holds the log, so it can show tampering but cannot confirm its absence.
Before this pass an empty witness, or the recorder's own witness trimmed along with the log, lifted L1 to PASS,
and a forger's key file next to the log was reported as SIGNED_TRUSTED. Expected results are the contract
AFTER the fix; a row that comes back BUG is a regression.

Run from the repository root:  python tests/attacks/forgery4.py
Writes results-forgery4.json next to this file; logs go to out/.
"""
import json
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import attacklib as A

T = A.Table()
A.OUT.mkdir(parents=True, exist_ok=True)


def last_seq(path):
    _, msgs = A.read_mcap(path)
    return max(int(b["seq"]) for _, b in A.links(msgs))


def not_pass(r, *must):
    ok = r["exit"] in (0, 1) and r["grades"].get("L1 integrity") != "PASS" and all(c in r["codes"] for c in must)
    return "OK" if ok and not r["traceback"] else "BUG"


for enc in ("json", "cdr"):
    # 1. end cut off, forged shutdown appended, an empty witness placed next to the log
    info = A.gen(f"f4-cut-empty-{enc}", defect="truncate", encoding=enc)
    pathlib.Path(info["path"] + ".witness.json").write_text(json.dumps({"entries": []}))
    r = A.verify(info["path"], pubkey="")
    T.add(f"cut end + EMPTY witness next to the log [{enc}]", "L1 not PASS; WITNESS_FROM_LOG", r, not_pass(r, "WITNESS_FROM_LOG"))

    # 2. the same empty witness, named on the command line: a named witness that confirms nothing must fail
    r = A.verify(info["path"], witness=info["path"] + ".witness.json", pubkey="")
    T.add(f"cut end + EMPTY witness named with --witness [{enc}]", "WITNESS_EMPTY fail, exit 1", r, "OK" if r["exit"] == 1 and "WITNESS_EMPTY" in r["fails"] else "BUG")

    # 3. end cut off, the recorder's own witness trimmed to the cut, left next to the log
    info = A.gen(f"f4-cut-trimmed-{enc}", defect="truncate", encoding=enc)
    wp = pathlib.Path(info["path"] + ".witness.json")
    w = json.loads(wp.read_text())
    keep = last_seq(info["path"])
    w["entries"] = [e for e in w["entries"] if int(e["seq"]) <= keep]
    wp.write_text(json.dumps(w))
    r = A.verify(info["path"], pubkey="")
    T.add(f"cut end + own witness trimmed to the cut, next to the log [{enc}]", "L1 not PASS; WITNESS_FROM_LOG", r, not_pass(r, "WITNESS_FROM_LOG"))

    # 4. no shutdown marker and the holder's own witness: cut or crash cannot be told, so the ending is unexplained
    info = A.gen(f"f4-cutoff-{enc}", defect="cutoff", encoding=enc)
    r = A.verify(info["path"], pubkey="")
    T.add(f"no shutdown marker, witness next to the log [{enc}]", "ENDING_UNEXPLAINED fail, exit 1", r, "OK" if r["exit"] == 1 and "ENDING_UNEXPLAINED" in r["fails"] else "BUG")

    # 5. outsider rebuilds the chain with their own key and leaves their key file next to the log
    info = A.gen(f"f4-forger-key-{enc}", defect="rechain-nokey", encoding=enc)
    _, msgs = A.read_mcap(info["path"])
    ann = next(m.body() for m in msgs if m.topic == A.SESSION_TOPIC and m.body().get("device_pubkey"))["device_pubkey"]
    real_key = pathlib.Path(info["path"] + ".pubkey.pem").read_bytes() if pathlib.Path(info["path"] + ".pubkey.pem").exists() else None
    pathlib.Path(info["path"] + ".pubkey.pem").write_text(ann)
    r = A.verify(info["path"], witness="")
    T.add(f"forged chain + forger's own key file next to the log [{enc}]", "no SIGNED_TRUSTED; SIGNED_ANNOUNCED", r, "OK" if "SIGNED_TRUSTED" not in r["codes"] and "SIGNED_ANNOUNCED" in r["codes"] else "BUG")

    # 6. the real device key file left next to the forged log still catches it
    if real_key:
        pathlib.Path(info["path"] + ".pubkey.pem").write_bytes(real_key)
        r = A.verify(info["path"], witness="")
        T.add(f"forged chain + the real key file next to the log [{enc}]", "KEY_MISMATCH fail", r, "OK" if "KEY_MISMATCH" in r["fails"] else "BUG")

    # guards: honest logs keep their results when the person checking names the files
    info = A.gen(f"f4-clean-{enc}", encoding=enc)
    r = A.verify(info["path"], witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"GUARD clean, witness and key named [{enc}]", "exit 0, L1 PASS, SIGNED_TRUSTED", r, "OK" if r["exit"] == 0 and r["grades"].get("L1 integrity") == "PASS" and "SIGNED_TRUSTED" in r["codes"] else "BUG")
    r = A.verify(info["path"])
    T.add(f"GUARD clean, witness and key found next to the log [{enc}]", "exit 0, L1 PARTIAL, no SIGNED_TRUSTED", r, "OK" if r["exit"] == 0 and r["grades"].get("L1 integrity") == "PARTIAL" and "SIGNED_TRUSTED" not in r["codes"] else "BUG")
    info = A.gen(f"f4-cutoff-named-{enc}", defect="cutoff", encoding=enc)
    r = A.verify(info["path"], witness=info["witness"], pubkey="")
    T.add(f"GUARD recorder died, witness named [{enc}]", "exit 0, ENDING_UNMARKED warn", r, "OK" if r["exit"] == 0 and "ENDING_UNMARKED" in r["codes"] else "BUG")

T.dump("forgery4")
