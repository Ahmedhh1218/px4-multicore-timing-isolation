"""Failure-aware rank statistics for TASK-042 (plan review r2: no arithmetic on infinities; exact Page).

A run value is a finite float (log tracking RMSE) or FAILURE (a tracking failure: abort or failsafe during TRACK).
FAILURE ranks above every finite value; two FAILUREs tie. Only ranks and signs are ever computed from FAILURE.
"""
import itertools
import math
from collections import Counter

FAILURE = "FAILURE"


def check_value(v):
    """FAILURE or a finite float; anything else (NaN, +/-inf, bool, str) is a programming or evidence error."""
    if v == FAILURE:
        return v
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(f"run value must be FAILURE or a finite number, got {v!r}")
    return float(v)


def log_rmse(rmse):
    """Log of a tracking RMSE; a non-positive or non-finite RMSE is an evidence error, never a silent value."""
    if isinstance(rmse, bool) or not isinstance(rmse, (int, float)) or not math.isfinite(rmse) or rmse <= 0:
        raise ValueError(f"tracking RMSE must be a positive finite number, got {rmse!r}")
    return math.log(rmse)


def _key(v):
    v = check_value(v)
    return (1, 0.0) if v == FAILURE else (0, v)


def midranks(values):
    """Ranks 1..k with midranks for ties (FAILURE above all finite values)."""
    order = sorted(range(len(values)), key=lambda i: _key(values[i]))
    ranks = [0.0] * len(values)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and _key(values[order[j + 1]]) == _key(values[order[i]]):
            j += 1
        for t in range(i, j + 1):
            ranks[order[t]] = (i + j) / 2.0 + 1.0
        i = j + 1
    return ranks


def page_exact(blocks, order):
    """Exact one-sided Page L test for an INCREASING trend along `order` (first condition expected smallest).

    blocks: list of dicts {condition: value}. L = sum over blocks of sum_j j * rank_j (j = position in `order`, 1-based).
    The null distribution is the exact convolution over blocks of each block's distribution of sum_j j * r_pi(j) over
    all k! permutations of that block's own (mid)ranks, so ties are handled exactly. Returns {L, p, blocks}.
    """
    k = len(order)
    dist = Counter({0: 1})
    observed = 0
    for blk in blocks:
        r = midranks([blk[c] for c in order])
        observed += int(round(2 * sum((j + 1) * r[j] for j in range(k))))
        per = Counter(int(round(2 * sum((j + 1) * p[j] for j in range(k)))) for p in itertools.permutations(r))
        total = sum(per.values())
        new = Counter()
        for a, ca in dist.items():
            for b, cb in per.items():
                new[a + b] += ca * cb / total
        dist = new
    p = sum(w for v, w in dist.items() if v >= observed)
    return {"L": observed / 2.0, "p": min(1.0, p), "blocks": len(blocks), "method": "exact (per-block permutation convolution)"}


def sign_test_worse(pairs):
    """One-sided exact sign test that `a` is worse (larger, FAILURE worst) than `b` within block.
    pairs: list of (a, b). Ties (including FAILURE vs FAILURE) are dropped. Returns {n, positive, p}."""
    pos = neg = 0
    for a, b in pairs:
        ka, kb = _key(a), _key(b)
        if ka > kb:
            pos += 1
        elif ka < kb:
            neg += 1
    n = pos + neg
    p = sum(math.comb(n, x) for x in range(pos, n + 1)) / 2 ** n if n else 1.0
    return {"n": n, "positive": pos, "negative": neg, "p": p}


def finite_log_ratios(pairs):
    """Paired log ratios (a - b on log values) for blocks where both are finite; None if any block has a FAILURE."""
    pairs = [(check_value(a), check_value(b)) for a, b in pairs]
    if any(a == FAILURE or b == FAILURE for a, b in pairs):
        return None
    return [a - b for a, b in pairs]
