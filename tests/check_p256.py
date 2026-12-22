r"""ECDSA P-256 device keys next to Ed25519: the checker decides the type from the public key.

Run from the repository root:  python tests/check_p256.py
Builds demo logs signed with a P-256 key (quaill gen --key-type p256), then edits them the way an attacker
would and checks the findings match what the same edit gives on an Ed25519-signed log.
"""
import hashlib
import pathlib
import shutil
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests" / "attacks"))

from cryptography.hazmat.primitives import hashes, serialization  # noqa: E402
from cryptography.hazmat.primitives.asymmetric import ec  # noqa: E402
from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature, encode_dss_signature  # noqa: E402

from quaill.engine import run  # noqa: E402
from quaill.gen import DEMO_SIGNER, generate  # noqa: E402
from quaill.keys import P256, P256_N, Signer, Verifier, key_id  # noqa: E402

import attacklib as A  # noqa: E402

N_HALF = P256_N // 2


def l1(rep) -> list:
    return rep.chain.findings if rep.chain else []


def l1_fails(rep) -> set:
    return {f.code for f in l1(rep) if f.severity == "fail"}


def l1_codes(rep) -> set:
    return {f.code for f in l1(rep)}


tmp = pathlib.Path(tempfile.mkdtemp(prefix="quaill-p256-"))
try:
    # ---- 1. keys: type from the bytes, key_id over the 65-byte uncompressed point ----
    s = Signer.from_seed(b"p256 test device", P256)
    assert s.key_type == P256 and len(s.pub_raw) == 65 and s.pub_raw[0] == 4
    assert s.key_id == hashlib.sha256(s.pub_raw).hexdigest()[:16]
    comp = s.key.public_key().public_bytes(serialization.Encoding.X962, serialization.PublicFormat.CompressedPoint)
    pem = tmp / "p.pem"
    s.save_public(str(pem))
    hexf = tmp / "p.hex"
    hexf.write_text(comp.hex() + "\n")
    for v in (Verifier(s.pub_raw), Verifier(comp), Verifier.load(str(pem)), Verifier.load(str(hexf))):
        assert v.key_type == P256 and v.key_id == s.key_id and v.pub_raw == s.pub_raw, v.key_id
    assert Verifier(DEMO_SIGNER.pub_raw).key_type == "ed25519" and Signer.generate().key_type == "ed25519"
    for bad in (b"\x04" * 64, b"\x05" + b"\x00" * 64, b"\x00" * 31):
        try:
            Verifier(bad)
            raise AssertionError(f"accepted a {len(bad)}-byte key")
        except ValueError:
            pass
    print("ok: key type from the public key; compressed, uncompressed, PEM and hex give one key_id = sha256(65-byte point)")

    # ---- 2. signature encodings: raw r||s and strict DER accepted, high-S rejected ----
    link = hashlib.sha256(b"a link").hexdigest()
    sig = bytes.fromhex(s.sign_link(link))
    assert len(sig) == 64 and int.from_bytes(sig[32:], "big") <= N_HALF
    v = Verifier(s.pub_raw)
    assert v.verify_link(link, sig.hex())
    r, s_ = int.from_bytes(sig[:32], "big"), int.from_bytes(sig[32:], "big")
    assert v.verify_link(link, encode_dss_signature(r, s_).hex()), "strict DER should verify"
    high = r.to_bytes(32, "big") + (P256_N - s_).to_bytes(32, "big")
    s.key.public_key().verify(encode_dss_signature(r, P256_N - s_), bytes.fromhex(link), ec.ECDSA(hashes.SHA256()))  # mathematically valid
    assert not v.verify_link(link, high.hex()), "high-S raw accepted"
    assert not v.verify_link(link, encode_dss_signature(r, P256_N - s_).hex()), "high-S DER accepted"
    assert not v.verify_link(hashlib.sha256(b"other").hexdigest(), sig.hex())
    assert not v.verify_link(link, sig[:63].hex()) and not v.verify_link(link, (sig + b"\x00").hex())
    assert not Verifier(DEMO_SIGNER.pub_raw).verify_link(link, sig.hex()), "a P-256 signature passed as Ed25519"
    # a chip that returns high-S: normalizing gives a signature that verifies
    der = s.key.sign(bytes.fromhex(link), ec.ECDSA(hashes.SHA256()))
    rr, ss = decode_dss_signature(der)
    from quaill.keys import p256_raw_low_s  # noqa: E402

    assert v.verify_link(link, p256_raw_low_s(encode_dss_signature(rr, P256_N - ss if ss <= N_HALF else ss)).hex())
    print("ok: raw r||s and strict DER verify; the high-S twin of a valid signature is rejected; normalized chip output verifies")

    # ---- 3. a whole demo log signed with P-256 ----
    ed = generate(str(tmp / "ed.mcap"), "delivery", None, True, 1)
    p2 = generate(str(tmp / "p.mcap"), "delivery", None, True, 1, key_type=P256)
    pk = Verifier.load(p2["pubkey"])
    assert pk.key_type == P256
    rep_ed = run(ed["path"], "quaill-control", ed["witness"], 2.0, ed["pubkey"])
    rep_p = run(p2["path"], "quaill-control", p2["witness"], 2.0, p2["pubkey"])
    assert not l1_fails(rep_p), [str(f.code) + " " + f.message for f in l1(rep_p)]
    assert rep_p.has("SIGNED_TRUSTED"), l1_codes(rep_p)
    assert l1_codes(rep_p) == l1_codes(rep_ed), (l1_codes(rep_p), l1_codes(rep_ed))
    assert rep_p.grades() == rep_ed.grades(), (rep_p.grades(), rep_ed.grades())
    assert any("P-256" in f.message for f in l1(rep_p) if f.code == "SIGNED_TRUSTED")
    print(f"ok: P-256 chain checks out against the supplied key; same L1 codes and grades as Ed25519 ({sorted(l1_codes(rep_p))})")

    def edited(src: str, name: str, fn) -> str:
        header, msgs = A.read_mcap(src)
        return A.write_mcap(str(tmp / name), header, fn(msgs))

    def flip_sig(msgs, k=40, mutate=None):
        idx = [i for i, m in enumerate(msgs) if m.topic == A.CHAIN_TOPIC]
        i = idx[k]
        b = msgs[i].body()
        sb = bytearray(bytes.fromhex(b["sig"]))
        if mutate:
            sb = mutate(sb)
        else:
            sb[5] ^= 0x01
        msgs[i] = msgs[i].with_body(dict(b, sig=bytes(sb).hex()))
        return msgs

    def flip_payload(msgs):
        i = next(i for i, m in enumerate(msgs) if m.topic == "/cmd_vel" and i > 200)
        d = bytearray(msgs[i].data)
        d[len(d) // 2] ^= 0x01
        msgs[i] = msgs[i].clone(data=bytes(d))
        return msgs

    # ---- 4. one edited byte ----
    for what, fn in (("signature", flip_sig), ("payload", flip_payload)):
        fp = edited(p2["path"], f"p-{what}.mcap", fn)
        fe = edited(ed["path"], f"ed-{what}.mcap", fn)
        rp = run(fp, "quaill-control", p2["witness"], 2.0, p2["pubkey"])
        re_ = run(fe, "quaill-control", ed["witness"], 2.0, ed["pubkey"])
        assert l1_fails(rp), f"{what}: edited P-256 log passed"
        assert l1_fails(rp) == l1_fails(re_), (what, l1_fails(rp), l1_fails(re_))
        if what == "signature":
            assert "SIGNATURE_INVALID" in l1_fails(rp), l1_fails(rp)
        print(f"ok: one edited {what} byte fails, same codes as Ed25519 ({sorted(l1_fails(rp))})")

    # ---- 5. wrong key of the same type ----
    other_p = tmp / "other-p.pem"
    Signer.from_seed(b"another p256 device", P256).save_public(str(other_p))
    other_e = tmp / "other-e.pem"
    Signer.from_seed(b"another ed25519 device").save_public(str(other_e))
    rp = run(p2["path"], "quaill-control", p2["witness"], 2.0, str(other_p))
    re_ = run(ed["path"], "quaill-control", ed["witness"], 2.0, str(other_e))
    assert l1_fails(rp) and l1_fails(rp) == l1_fails(re_), (l1_fails(rp), l1_fails(re_))
    assert l1_codes(rp) == l1_codes(re_), (l1_codes(rp), l1_codes(re_))
    print(f"ok: wrong P-256 key gives the same codes as a wrong Ed25519 key ({sorted(l1_fails(rp))})")
    # and a key of the other type
    rx = run(p2["path"], "quaill-control", p2["witness"], 2.0, str(other_e))
    assert "KEY_MISMATCH" in l1_fails(rx), l1_fails(rx)
    print("ok: an Ed25519 key supplied for a P-256 chain -> KEY_MISMATCH")

    # ---- 6. high-S (malleated) signature in the file ----
    def malleate(sb):
        r_, s2 = sb[:32], int.from_bytes(sb[32:], "big")
        return bytearray(bytes(r_) + (P256_N - s2).to_bytes(32, "big"))

    fm = edited(p2["path"], "p-highs.mcap", lambda m: flip_sig(m, 40, malleate))
    rm = run(fm, "quaill-control", p2["witness"], 2.0, p2["pubkey"])
    assert "SIGNATURE_INVALID" in l1_fails(rm), l1_fails(rm)
    print("ok: a malleated high-S signature in the log -> SIGNATURE_INVALID (only low-S accepted)")

    # ---- 7. mixed key types in one chain ----
    def mix(msgs):
        idx = [i for i, m in enumerate(msgs) if m.topic == A.CHAIN_TOPIC]
        for i in idx[len(idx) // 2 :]:
            b = msgs[i].body()
            msgs[i] = msgs[i].with_body(dict(b, key_id=DEMO_SIGNER.key_id, sig=DEMO_SIGNER.sign_link(b["link"])))
        return msgs

    fx = edited(p2["path"], "p-mixed.mcap", mix)
    for pub in (p2["pubkey"], ed["pubkey"], ""):
        rx = run(fx, "quaill-control", p2["witness"], 2.0, pub)
        assert "KEY_CHANGED" in l1_fails(rx), (pub, l1_fails(rx))
    print("ok: half the chain re-signed with an Ed25519 key -> KEY_CHANGED (with the P-256 key, the Ed25519 key, or none)")

    print("ok: p256")
finally:
    shutil.rmtree(tmp, ignore_errors=True)
