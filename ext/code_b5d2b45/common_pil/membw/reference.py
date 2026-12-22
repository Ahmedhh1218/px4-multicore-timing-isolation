"""Independent numpy reference for MB1 (spec mb-spec-1), written from the specification.

Recomputes the final per-thread array checksums (bw and cpu modes) and the pointer-chase victim's
final index, so agreement with the C binary is evidence it computes the specified function.
Every constant is read from mb1_spec.json.
"""
import json
from pathlib import Path

import numpy as np

SPEC_PATH = Path(__file__).with_name("mb1_spec.json")
M32 = 0xFFFFFFFF


def load_spec(path=SPEC_PATH):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def _mix_scalar(x):
    x &= M32
    x ^= x >> 16
    x = (x * 0x7FEB352D) & M32
    x ^= x >> 15
    x = (x * 0x846CA68B) & M32
    x ^= x >> 16
    return x


def _mix_array(x):
    x = x.astype(np.uint32)
    x ^= x >> np.uint32(16)
    x *= np.uint32(0x7FEB352D)
    x ^= x >> np.uint32(15)
    x *= np.uint32(0x846CA68B)
    x ^= x >> np.uint32(16)
    return x


def thread_seed(p, t):
    return _mix_scalar(p["SEED"] ^ ((t * 0x85EBCA6B + 1) & M32))


def triad_checksum(p, t, elems):
    """Final (sum64, xor32) of array `a` for thread t: a = b + K*c, uint32 wrapping (idempotent, pass-count independent)."""
    s = thread_seed(p, t)
    i = np.arange(elems, dtype=np.uint32)
    b = _mix_array(np.uint32(s) ^ i)
    c = _mix_array(np.uint32(s) + i * np.uint32(0x9E3779B9) + np.uint32(1))
    a = (b + np.uint32(p["MULT_K"]) * c).astype(np.uint32)
    return int(a.astype(np.uint64).sum()), int(np.bitwise_xor.reduce(a))


def chase_final_index(p, nbytes, steps):
    n = nbytes // p["PROBE_NODE_BYTES"]
    perm = list(range(n))
    for i in range(n - 1, 0, -1):  # Sattolo: one cycle through every node
        j = _mix_scalar(p["SEED"] ^ ((i * 0x9E3779B1) & M32)) % i
        perm[i], perm[j] = perm[j], perm[i]
    nxt = [0] * n
    for i in range(n):
        nxt[perm[i]] = perm[(i + 1) % n]
    idx = 0
    for _ in range(steps):
        idx = nxt[idx]
    return idx
