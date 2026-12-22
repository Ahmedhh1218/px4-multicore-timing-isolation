"""Small, dependency-light statistics for the TASK-034 confirmatory analysis (numpy only).

Implements exactly what mb_matrix.json declares: Mann-Whitney U (exact permutation p for small samples via a
rank-sum dynamic programme that handles ties; normal approximation with tie correction otherwise), Kruskal-Wallis
(chi-square survival function in closed form for 3 groups), Hodges-Lehmann shift, Cliff's delta, percentile bootstrap
CIs over runs, and Holm's step-down correction. Tests cross-check against scipy when it is installed.
"""
import itertools
import math

import numpy as np


def rankdata(x):
    """Midranks (ties averaged), 1-based."""
    x = np.asarray(x, dtype=float)
    order = np.argsort(x, kind="mergesort")
    ranks = np.empty(len(x))
    i = 0
    while i < len(x):
        j = i
        while j + 1 < len(x) and x[order[j + 1]] == x[order[i]]:
            j += 1
        ranks[order[i:j + 1]] = (i + j) / 2.0 + 1.0
        i = j + 1
    return ranks


def mann_whitney(a, b, exact_max_n=12):
    """Two-sided Mann-Whitney U. Returns dict with u (for a), p, method."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    n1, n2 = len(a), len(b)
    if n1 == 0 or n2 == 0:
        raise ValueError("empty group")
    allv = np.concatenate([a, b])
    r = rankdata(allv)
    r1 = r[:n1].sum()
    u1 = r1 - n1 * (n1 + 1) / 2.0
    n = n1 + n2
    if max(n1, n2) <= exact_max_n:
        p = _exact_p(r, n1)
        method = "exact permutation (rank-sum dynamic programme, ties handled)"
    else:
        _, counts = np.unique(allv, return_counts=True)
        tie = (counts ** 3 - counts).sum()
        sigma2 = n1 * n2 / 12.0 * ((n + 1) - tie / (n * (n - 1)))
        mu = n1 * n2 / 2.0
        if sigma2 <= 0:
            p = 1.0
        else:
            z = (abs(u1 - mu) - 0.5) / math.sqrt(sigma2)  # continuity correction
            p = math.erfc(max(z, 0.0) / math.sqrt(2.0))
        method = "normal approximation with tie and continuity correction"
    return {"u": float(u1), "p": float(min(1.0, p)), "method": method, "n1": n1, "n2": n2}


def _exact_p(ranks, n1):
    """P(|T - E[T]| >= |t_obs - E[T]|) over all C(N, n1) assignments, T the rank sum of group 1."""
    scaled = np.rint(np.asarray(ranks) * 2).astype(int)  # midranks are multiples of 0.5
    total = int(scaled.sum())
    t_obs = int(scaled[:n1].sum())
    # ways[k][s] = number of k-subsets with scaled sum s
    ways = [dict() for _ in range(n1 + 1)]
    ways[0][0] = 1
    for v in scaled:
        v = int(v)
        for k in range(min(n1, len(scaled)), 0, -1):
            for s, c in list(ways[k - 1].items()):
                ways[k][s + v] = ways[k].get(s + v, 0) + c
    dist = ways[n1]
    denom = math.comb(len(scaled), n1)
    mean = n1 * total / len(scaled)
    dev = abs(t_obs - mean)
    return sum(c for s, c in dist.items() if abs(s - mean) >= dev - 1e-9) / denom


def kruskal_wallis(groups):
    groups = [np.asarray(g, float) for g in groups]
    allv = np.concatenate(groups)
    n = len(allv)
    r = rankdata(allv)
    h, start = 0.0, 0
    for g in groups:
        rg = r[start:start + len(g)]
        h += rg.sum() ** 2 / len(g)
        start += len(g)
    h = 12.0 / (n * (n + 1)) * h - 3 * (n + 1)
    _, counts = np.unique(allv, return_counts=True)
    corr = 1 - (counts ** 3 - counts).sum() / (n ** 3 - n)
    h = h / corr if corr > 0 else h
    df = len(groups) - 1
    p = math.exp(-h / 2.0) if df == 2 else _chi2_sf(h, df)
    return {"h": float(h), "df": df, "p": float(p)}


def _chi2_sf(x, df):
    """Survival function of chi-square via the regularised upper incomplete gamma (series/continued fraction)."""
    a, xx = df / 2.0, x / 2.0
    if xx <= 0:
        return 1.0
    if xx < a + 1:  # series for P, return 1 - P
        term = s = 1.0 / a
        n = a
        for _ in range(500):
            n += 1
            term *= xx / n
            s += term
            if abs(term) < abs(s) * 1e-14:
                break
        return 1.0 - s * math.exp(-xx + a * math.log(xx) - math.lgamma(a))
    tiny, b, c = 1e-300, xx + 1 - a, 1 / 1e-300
    d = 1 / b
    h = d
    for i in range(1, 500):
        an = -i * (i - a)
        b += 2
        d = an * d + b
        d = tiny if abs(d) < tiny else d
        c = b + an / c
        c = tiny if abs(c) < tiny else c
        d = 1 / d
        delta = d * c
        h *= delta
        if abs(delta - 1) < 1e-14:
            break
    return math.exp(-xx + a * math.log(xx) - math.lgamma(a)) * h


def hodges_lehmann(a, b):
    """Median of all pairwise differences a_i - b_j (shift of a relative to b)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.median((a[:, None] - b[None, :]).ravel()))


def cliffs_delta(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    gt = (a[:, None] > b[None, :]).sum()
    lt = (a[:, None] < b[None, :]).sum()
    return float((gt - lt) / (len(a) * len(b)))


def bootstrap_ci(a, b, stat, resamples=10000, seed=20260921, level=0.95):
    """Percentile bootstrap over runs: resample each group with replacement, recompute stat(a*, b*)."""
    rng = np.random.default_rng(seed)
    a, b = np.asarray(a, float), np.asarray(b, float)
    out = np.empty(resamples)
    for i in range(resamples):
        out[i] = stat(rng.choice(a, len(a), replace=True), rng.choice(b, len(b), replace=True))
    lo, hi = np.quantile(out, [(1 - level) / 2, 1 - (1 - level) / 2])
    return [float(lo), float(hi)]


def holm(pvalues):
    """Holm step-down adjusted p-values, in input order."""
    m = len(pvalues)
    order = sorted(range(m), key=lambda i: pvalues[i])
    adj, running = [0.0] * m, 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (m - rank) * pvalues[i]))
        adj[i] = running
    return adj


def contrast(a, b, resamples=10000, seed=20260921):
    """Full effect-size record for one contrast (a relative to b)."""
    mw = mann_whitney(a, b)
    hl_ci = bootstrap_ci(a, b, hodges_lehmann, resamples, seed)
    cd_ci = bootstrap_ci(a, b, cliffs_delta, resamples, seed + 1)
    return {"n_a": len(a), "n_b": len(b), "median_a": float(np.median(a)), "median_b": float(np.median(b)),
            "hodges_lehmann_shift": hodges_lehmann(a, b), "hl_ci95": hl_ci,
            "cliffs_delta": cliffs_delta(a, b), "cliffs_delta_ci95": cd_ci,
            "mann_whitney": mw, "ci_half_width": (hl_ci[1] - hl_ci[0]) / 2.0}


def exhaustive_pairs(n1, n2):  # used by tests to brute-force the exact distribution
    return itertools.combinations(range(n1 + n2), n1)


# ---------------------------------------------------------------------------------------------------------------------
# Block-aware (paired) statistics for randomised complete blocks (design mb-2)
# ---------------------------------------------------------------------------------------------------------------------

def signed_rank_exact(d):
    """Exact two-sided Wilcoxon signed-rank test on differences d (zeros dropped, ties by midranks).

    The null distribution of W+ is enumerated by a dynamic programme over doubled midranks, so ties are handled exactly.
    Returns {w_plus, n_nonzero, n_dropped_zero, p, method}.
    """
    d = np.asarray(d, float)
    n_all = len(d)
    d = d[d != 0]
    n = len(d)
    if n == 0:
        return {"w_plus": 0.0, "n_nonzero": 0, "n_dropped_zero": n_all, "p": 1.0, "method": "no non-zero differences"}
    scaled = np.rint(2 * rankdata(np.abs(d))).astype(np.int64)
    total = int(scaled.sum())
    obs = int(scaled[d > 0].sum())
    counts = np.zeros(total + 1, dtype=np.int64)
    counts[0] = 1
    for v in scaled:
        nxt = counts.copy()
        nxt[v:] += counts[:total + 1 - v]
        counts = nxt
    dev = abs(obs - total / 2.0)
    s = np.arange(total + 1)
    p = counts[np.abs(s - total / 2.0) >= dev - 1e-9].sum() / float(2 ** n)
    return {"w_plus": obs / 2.0, "n_nonzero": n, "n_dropped_zero": n_all - n, "p": float(min(1.0, p)),
            "method": "exact signed-rank permutation (dynamic programme, ties by midranks)"}


def friedman(matrix):
    """Friedman test. matrix: rows = blocks, columns = conditions. Tie-corrected; chi-square with k-1 df."""
    x = np.asarray(matrix, float)
    n, k = x.shape
    ranks = np.vstack([rankdata(row) for row in x])
    r = ranks.sum(axis=0)
    q = 12.0 / (n * k * (k + 1)) * float((r ** 2).sum()) - 3.0 * n * (k + 1)
    tie = 0.0
    for row in x:
        _, c = np.unique(row, return_counts=True)
        tie += float((c ** 3 - c).sum())
    corr = 1.0 - tie / (n * k * (k * k - 1))
    q = q / corr if corr > 0 else q
    df = k - 1
    p = math.exp(-q / 2.0) if df == 2 else _chi2_sf(q, df)
    return {"q": float(q), "df": df, "p": float(p), "blocks": n, "conditions": k}


def paired_hodges_lehmann(d):
    """Median of the Walsh averages (d_i + d_j)/2, i <= j: the Hodges-Lehmann estimate of a paired location shift."""
    d = np.asarray(d, float)
    i, j = np.triu_indices(len(d))
    return float(np.median((d[i] + d[j]) / 2.0))


def block_bootstrap_ci(d, stat=paired_hodges_lehmann, resamples=10000, seed=20260921, level=0.95):
    """Percentile bootstrap that resamples whole blocks (the within-block difference is the block's unit)."""
    rng = np.random.default_rng(seed)
    d = np.asarray(d, float)
    out = np.empty(resamples)
    for i in range(resamples):
        out[i] = stat(rng.choice(d, len(d), replace=True))
    lo, hi = np.quantile(out, [(1 - level) / 2, 1 - (1 - level) / 2])
    return [float(lo), float(hi)]


def familywise_key(family_size=3, alpha=0.05):
    """Output key of the Bonferroni familywise CI: 'hl_ci_familywise_98_33' for the three-contrast family of mb-2..mb-4."""
    pct = 100.0 * (1.0 - alpha / family_size)
    return "hl_ci_familywise_" + f"{pct:.2f}".replace(".", "_")


def paired_contrast(a_by_block, b_by_block, resamples=10000, seed=20260921, *, familywise=False, family_size=3,
                    alpha=0.05):
    """Blocked effect record for a contrast (a relative to b). Inputs map block number -> value; blocks must match exactly."""
    if set(a_by_block) != set(b_by_block):
        raise ValueError("contrast groups do not cover the same blocks")
    blocks = sorted(a_by_block)
    d = np.array([a_by_block[k] - b_by_block[k] for k in blocks], float)
    sr = signed_rank_exact(d)
    ci = block_bootstrap_ci(d, resamples=resamples, seed=seed)
    out = {"blocks": len(blocks), "paired_differences": [float(x) for x in d], "median_paired_difference": float(np.median(d)),
           "hodges_lehmann_paired": paired_hodges_lehmann(d), "hl_ci95": ci,
           "fraction_blocks_positive": float((d > 0).mean()), "signed_rank": sr, "ci_half_width": (ci[1] - ci[0]) / 2.0}
    if familywise:
        # The confirmatory magnitude claims share a family (three in mb-2..mb-4, four in mb-5). Secondary/descriptive
        # contrasts do not need this extra CI. For family_size 3 the key and level are exactly those of the frozen analyses.
        out[familywise_key(family_size, alpha)] = block_bootstrap_ci(d, resamples=resamples, seed=seed,
                                                                     level=1.0 - alpha / family_size)
    return out


def page_trend(rows_by_block):
    """Page's L test for an ordered alternative across k conditions in b blocks (TASK-041 dose-response, secondary).

    rows_by_block: list of per-block lists of k values in the predicted DECREASING order (first expected largest).
    Values are ranked within each block (1 = smallest, midranks for ties); with the predicted order the ranks should fall,
    so L uses weights k..1. Normal approximation (b >= 12 is the usual threshold); one-sided p for the predicted order.
    """
    import math
    b, k = len(rows_by_block), len(rows_by_block[0])
    L = 0.0
    for row in rows_by_block:
        order = sorted(range(k), key=lambda i: row[i])
        ranks = [0.0] * k
        i = 0
        while i < k:
            j = i
            while j + 1 < k and row[order[j + 1]] == row[order[i]]:
                j += 1
            for t in range(i, j + 1):
                ranks[order[t]] = (i + j) / 2.0 + 1.0
            i = j + 1
        L += sum((k - pos) * ranks[pos] for pos in range(k))
    mean = b * k * (k + 1) ** 2 / 4.0
    var = b * k ** 2 * (k + 1) * (k ** 2 - 1) / 144.0
    z = (L - mean) / math.sqrt(var)
    return {"L": L, "blocks": b, "conditions": k, "z": z, "p_one_sided": 0.5 * math.erfc(z / math.sqrt(2.0))}


def page_trend_exact(rows_by_block, permutations=20000, seed=20260921):
    """Page's L with a Monte Carlo within-block permutation p-value (review r1, finding 14): under H0 the k values of
    each block are exchangeable, so each block's values are permuted independently; ties keep their midranks. The
    one-sided p is (1 + #{L_perm >= L_obs}) / (1 + permutations). The normal approximation is reported alongside."""
    rng = np.random.default_rng(seed)
    approx = page_trend(rows_by_block)
    obs = approx["L"]
    data = [list(r) for r in rows_by_block]
    ge = 0
    for _ in range(permutations):
        perm = [list(rng.permutation(r)) for r in data]
        if page_trend(perm)["L"] >= obs - 1e-9:
            ge += 1
    return {**approx, "p_one_sided_normal_approx": approx["p_one_sided"],
            "p_one_sided": (1 + ge) / (1 + permutations), "permutations": permutations, "seed": seed}
