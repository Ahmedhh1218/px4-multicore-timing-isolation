"""TASK-043 Experiment 8 (design mx4-1; plan sections 27-32): frozen pulse trains for P* and BW+P*, with Experiment 6's
rules exactly (trains3's single-dose window and boundary rule), seeded per slot by SHA-256("mx4-1|<slot>"). trains3 and
its frozen mx3-1 trains are not changed. Conditions: P<d> and BWP<d> (d in 40..80) are single <d> ms pulses; C0 and BW
have no train."""
import hashlib
import random
import re

from common_pil.armed_mx2 import trains3

DESIGN_VERSION = "mx4-1"
COND_RE = re.compile(r"^(?:BW)?P(40|50|60|70|80)$")


def dose(condition):
    m = COND_RE.match(condition)
    return int(m.group(1)) if m else None


def slot_seed(slot):
    return int.from_bytes(hashlib.sha256(f"{DESIGN_VERSION}|{slot}".encode()).digest()[:8], "big")


def train(slot, condition, windows=trains3.WINDOWS):
    d = dose(condition)
    if d is None:
        return []
    rng = random.Random(slot_seed(slot))
    out, prev_end = [], None
    for n in range(windows):
        for _ in range(trains3.MAX_REDRAWS):
            w = [(1000 * n + s, L) for s, L in trains3._window(rng, f"P{d}")]
            if prev_end is None or w[0][0] - prev_end >= trains3.MIN_GAP_MS:
                break
        else:
            raise RuntimeError(f"{slot}: window {n} could not satisfy the boundary gap")
        out.extend([list(p) for p in w])
        prev_end = w[-1][0] + w[-1][1]
    return out


def check(tr, condition):
    d = dose(condition)
    return tr == [] if d is None else trains3.check(tr, f"P{d}")


def all_trains(rows):
    out = {}
    for r in rows:
        tr = train(r["slot"], r["condition"])
        out[r["slot"]] = {"condition": r["condition"], "seed": slot_seed(r["slot"]), "train": tr,
                          "sha256": trains3.train_sha256(tr)}
    return out
