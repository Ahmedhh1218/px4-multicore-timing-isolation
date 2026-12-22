#!/usr/bin/env python3
"""TASK-043 Experiment 6 (design mx3-1): frozen pulse-train generator (plan section 13.2). Stdlib only, deterministic.

Window n is [n, n + 1) s from the controller's start t0. Every pulse is (start_ms from t0, length_ms), integers.
- Single-pulse doses P40..P80 (length L): one pulse per window at offset u ~ U(0, 1000 - L) ms.
- P20X4: u ~ U(25, 205) ms; pulses k = 0..3 at u + 247 k + j_k, j_k ~ U(-25, 25) ms (all inside the window; spacing
  within a window 177-317 ms; 247 ms is incommensurate with PX4's 4 ms and 10 ms loops, plan section 14 item 3).
- Boundary rule: a window is redrawn from the same stream until its first pulse starts >= MIN_GAP_MS after the end of
  the previous pulse.
Seed per slot: the first 8 bytes of SHA-256("mx3-1|<slot>") into random.Random.

    python3 -m common_pil.armed_mx2.trains3 OUT_JSON      # writes the frozen train file for every slot of mx3-1
"""
import hashlib
import json
import math
import random
import sys

DESIGN_VERSION = "mx3-1"
WINDOWS = 60
MIN_GAP_MS = 150
MAX_REDRAWS = 1000
SINGLE = {"P40": 40, "P50": 50, "P60": 60, "P70": 70, "P80": 80}
MULTI = {"P20X4": {"length_ms": 20, "per_window": 4, "spacing_ms": 247, "jitter_ms": 25, "u_ms": (25, 205)}}
PAUSE_CONDITIONS = tuple(SINGLE) + tuple(MULTI)


def slot_seed(slot):
    return int.from_bytes(hashlib.sha256(f"{DESIGN_VERSION}|{slot}".encode()).digest()[:8], "big")


def _window(rng, condition):
    if condition in SINGLE:
        L = SINGLE[condition]
        return [(round(rng.uniform(0, 1000 - L)), L)]
    m = MULTI[condition]
    u = rng.uniform(*m["u_ms"])
    return [(round(u + m["spacing_ms"] * k + rng.uniform(-m["jitter_ms"], m["jitter_ms"])), m["length_ms"])
            for k in range(m["per_window"])]


def train(slot, condition, windows=WINDOWS):
    """[[start_ms, length_ms], ...] from t0 for one slot (empty for a non-pause condition)."""
    if condition not in PAUSE_CONDITIONS:
        return []
    rng = random.Random(slot_seed(slot))
    out, prev_end = [], None
    for n in range(windows):
        for _ in range(MAX_REDRAWS):
            w = [(1000 * n + s, L) for s, L in _window(rng, condition)]
            if prev_end is None or w[0][0] - prev_end >= MIN_GAP_MS:
                break
        else:
            raise RuntimeError(f"{slot}: window {n} could not satisfy the {MIN_GAP_MS} ms boundary gap")
        out.extend([list(p) for p in w])
        prev_end = w[-1][0] + w[-1][1]
    return out


def check(tr, condition):
    """Structural invariants of a train (used by the tests and by evidence replay)."""
    if condition not in PAUSE_CONDITIONS:
        return tr == []
    per = 1 if condition in SINGLE else MULTI[condition]["per_window"]
    L = SINGLE.get(condition) or MULTI[condition]["length_ms"]
    if len(tr) != WINDOWS * per or any(p[1] != L for p in tr):
        return False
    for i, (s, l) in enumerate(tr):
        n = i // per
        if not (1000 * n <= s and s + l <= 1000 * (n + 1)):
            return False
        if i and s - (tr[i - 1][0] + tr[i - 1][1]) < (MIN_GAP_MS if i % per == 0 else 1):
            return False
    return True


def train_sha256(tr):
    return hashlib.sha256(json.dumps(tr, separators=(",", ":")).encode()).hexdigest()


def phase_residues(starts_ms):
    """Descriptive aliasing diagnostic (plan section 14 item 3): counts of pulse-start residues modulo 4 ms and 10 ms,
    from start times in ms relative to t0 (floats allowed: executed starts)."""
    out = {}
    for m in (4, 10):
        c = [0] * m
        for s in starts_ms:
            c[int(math.floor(s)) % m] += 1
        out[f"mod{m}"] = c
    return out


def all_trains(rows):
    """{slot: {"condition", "seed", "train"}} for schedule rows [{slot, condition}, ...]."""
    out = {}
    for r in rows:
        tr = train(r["slot"], r["condition"])
        out[r["slot"]] = {"condition": r["condition"], "seed": slot_seed(r["slot"]), "train": tr, "sha256": train_sha256(tr)}
    return out


if __name__ == "__main__":
    from common_pil.armed_mx2 import design2
    rows = []
    d = design2.load_mx3(allow_draft=True)[0]
    for stage in ("M0", "M1", "MX"):
        rows += design2.schedule(d, stage, conditions=tuple(d["conditions"]))
    tr = all_trains(rows)
    assert all(check(v["train"], v["condition"]) for v in tr.values())
    payload = {"design_version": DESIGN_VERSION, "generator": "common_pil/armed_mx2/trains3.py", "windows": WINDOWS,
               "min_gap_ms": MIN_GAP_MS, "slots": tr}
    with open(sys.argv[1], "w") as fh:
        fh.write(json.dumps(payload, indent=1, sort_keys=True) + "\n")
