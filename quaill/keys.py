"""Device keys for signing chain links (Ed25519 or ECDSA P-256).

A recorder signs each link with a key that does not live next to the log. Anyone can then check
that a chain was produced by that key, and nobody without the key can rebuild it. The key is
authentic only if it is known outside the file: supplied to the checker (--pubkey), registered
with the witness, or listed in the robot's technical file. A key announced inside the bag alone
only proves the chain is self-consistent.

Two key types. The type is decided by the public key itself, never by a field in the log:

  ed25519  public key: 32 raw bytes. Signature: 64 bytes (RFC 8032) over the 32 link bytes.
           The default everywhere.
  p256     ECDSA on NIST P-256 with SHA-256, for secure elements that only do P-256 (ATECC608B,
           OPTIGA Trust M, TPM 2.0). Public key: 65-byte uncompressed SEC1 point (04||X||Y); a
           33-byte compressed point (02/03||X) is accepted on input and expanded. The signed
           message is the 32 link bytes, hashed with SHA-256 by ECDSA, so a chip that signs a
           prehashed digest is given sha256(link bytes). Signature: 64 bytes r||s, big-endian,
           32 bytes each (what the chips output); strict DER (SEQUENCE of two INTEGERs) is also
           accepted. Only low-S signatures are accepted (s <= n/2): for any valid (r, s), (r, n-s)
           is valid too, and the checker keeps one encoding per signature so a link's signature
           cannot be swapped for a second valid one. Signers here normalize to low-S; a recorder
           that takes signatures from a chip must do the same (s = n - s when s > n/2).

key_id: first 16 hex chars of sha256 of the public key bytes as stored: the 32 raw bytes for
Ed25519, the 65-byte uncompressed point for P-256 (also when the key was given compressed or as PEM).
"""
from __future__ import annotations

import hashlib
from pathlib import Path

try:
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey, Ed25519PublicKey
    from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature, encode_dss_signature

    CRYPTO = True
except Exception:  # pragma: no cover
    CRYPTO = False
    Ed25519PrivateKey = Ed25519PublicKey = None  # type: ignore

ED25519 = "ed25519"
P256 = "p256"
KEY_TYPES = (ED25519, P256)
P256_N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551  # order of the P-256 group


def key_id(pub_raw: bytes) -> str:
    """Short, stable identifier of a public key: first 16 hex chars of sha256(public key bytes as stored)."""
    return hashlib.sha256(pub_raw).hexdigest()[:16]


def key_type_of(pub_raw: bytes) -> str:
    """ed25519 or p256, from the public key bytes alone."""
    if len(pub_raw) == 32:
        return ED25519
    if (len(pub_raw) == 65 and pub_raw[0] == 4) or (len(pub_raw) == 33 and pub_raw[0] in (2, 3)):
        return P256
    raise ValueError(f"public key is {len(pub_raw)} bytes: expected 32 (Ed25519), or 65 or 33 (P-256 SEC1 point)")


def _p256_point(pub) -> bytes:
    return pub.public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)


def p256_raw_low_s(der: bytes) -> bytes:
    """DER ECDSA signature -> 64-byte r||s with s normalized to the low half."""
    r, s = decode_dss_signature(der)
    if s > P256_N // 2:
        s = P256_N - s
    return r.to_bytes(32, "big") + s.to_bytes(32, "big")


def _parse_p256_sig(sig: bytes) -> tuple[int, int]:
    """r, s from a raw r||s (64 bytes) or strict DER signature. Raises on anything else."""
    if len(sig) == 64:
        return int.from_bytes(sig[:32], "big"), int.from_bytes(sig[32:], "big")
    r, s = decode_dss_signature(sig)
    if encode_dss_signature(r, s) != sig:  # one encoding per (r, s)
        raise ValueError("signature is not strict DER")
    return r, s


class Signer:
    def __init__(self, private_key):
        self.key = private_key
        if isinstance(private_key, Ed25519PrivateKey):
            self.key_type = ED25519
            self.pub_raw = private_key.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)
        elif isinstance(private_key, ec.EllipticCurvePrivateKey) and isinstance(private_key.curve, ec.SECP256R1):
            self.key_type = P256
            self.pub_raw = _p256_point(private_key.public_key())
        else:
            raise ValueError("private key is neither Ed25519 nor ECDSA P-256")
        self.key_id = key_id(self.pub_raw)

    @staticmethod
    def _need_crypto(key_type: str = ED25519) -> None:
        if not CRYPTO:
            raise RuntimeError("the 'cryptography' package is required for signing")
        if key_type not in KEY_TYPES:
            raise ValueError(f"unknown key type {key_type}; have {', '.join(KEY_TYPES)}")

    @classmethod
    def from_seed(cls, seed: bytes, key_type: str = ED25519) -> "Signer":
        cls._need_crypto(key_type)
        d = hashlib.sha256(seed).digest()
        if key_type == P256:
            return cls(ec.derive_private_key(int.from_bytes(d, "big") % (P256_N - 1) + 1, ec.SECP256R1()))
        return cls(Ed25519PrivateKey.from_private_bytes(d))

    @classmethod
    def generate(cls, key_type: str = ED25519) -> "Signer":
        cls._need_crypto(key_type)
        return cls(ec.generate_private_key(ec.SECP256R1()) if key_type == P256 else Ed25519PrivateKey.generate())

    @classmethod
    def load(cls, path: str) -> "Signer":
        cls._need_crypto()
        return cls(serialization.load_pem_private_key(Path(path).read_bytes(), password=None))

    def save(self, path: str) -> None:
        Path(path).write_bytes(self.key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))

    def save_public(self, path: str) -> None:
        Path(path).write_bytes(self.key.public_key().public_bytes(serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))

    def pub_hex(self) -> str:
        return self.pub_raw.hex()

    def sign_link(self, link_hex: str) -> str:
        msg = bytes.fromhex(link_hex)
        if self.key_type == P256:
            try:  # RFC 6979 deterministic nonces where the installed cryptography supports them
                alg = ec.ECDSA(hashes.SHA256(), deterministic_signing=True)
            except TypeError:
                alg = ec.ECDSA(hashes.SHA256())
            return p256_raw_low_s(self.key.sign(msg, alg)).hex()
        return self.key.sign(msg).hex()


class Verifier:
    def __init__(self, pub_raw: bytes):
        if not CRYPTO:
            raise RuntimeError("the 'cryptography' package is required for signature checks")
        self.key_type = key_type_of(pub_raw)
        if self.key_type == P256:
            self.key = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), pub_raw)
            pub_raw = _p256_point(self.key)  # stored form: the 65-byte uncompressed point
        else:
            self.key = Ed25519PublicKey.from_public_bytes(pub_raw)
        self.pub_raw = pub_raw
        self.key_id = key_id(pub_raw)

    @classmethod
    def from_hex(cls, pub_hex: str) -> "Verifier":
        return cls(bytes.fromhex("".join(pub_hex.split())))

    @classmethod
    def load(cls, path: str) -> "Verifier":
        """PEM public key (Ed25519 or P-256), or a file holding the key in hex: 64 hex chars (Ed25519), 130 or 66 (P-256)."""
        data = Path(path).read_bytes()
        text = data.decode("ascii", errors="ignore").strip()
        if "-----BEGIN" in text:
            if not CRYPTO:
                raise RuntimeError("the 'cryptography' package is required for signature checks")
            k = serialization.load_pem_public_key(data)
            if isinstance(k, Ed25519PublicKey):
                return cls(k.public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw))
            if isinstance(k, ec.EllipticCurvePublicKey) and isinstance(k.curve, ec.SECP256R1):
                return cls(_p256_point(k))
            raise ValueError("public key is neither Ed25519 nor ECDSA P-256")
        return cls.from_hex(text)

    @property
    def label(self) -> str:
        """'' for Ed25519 (the default, so existing report text stays as it was), ' (P-256)' otherwise."""
        return " (P-256)" if self.key_type == P256 else ""

    def verify_link(self, link_hex: str, sig_hex: str) -> bool:
        try:
            sig, msg = bytes.fromhex(sig_hex), bytes.fromhex(link_hex)
            if self.key_type == P256:
                r, s = _parse_p256_sig(sig)
                if not (0 < r < P256_N and 0 < s <= P256_N // 2):  # high-S rejected: see module docstring
                    return False
                self.key.verify(encode_dss_signature(r, s), msg, ec.ECDSA(hashes.SHA256()))
            else:
                if len(sig) != 64:
                    return False
                self.key.verify(sig, msg)
            return True
        except Exception:
            return False
