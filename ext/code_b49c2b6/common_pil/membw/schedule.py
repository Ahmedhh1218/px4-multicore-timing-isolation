"""Deterministic, block-balanced randomized run order for the TASK-034 matrix.

Each block contains every condition of the stage exactly once, in an order drawn from a seeded RNG that depends
only on (seed, block number), so extending the matrix by more blocks never changes earlier blocks and the order can be
regenerated and audited from the frozen matrix file alone.
"""
import random


def block_order(seed, block, conditions, method="shuffle"):
    """Run order of one block. 'shuffle' (TASK-034, mb-1..mb-4: unchanged) or 'williams' (TASK-041, mb-5)."""
    if method == "williams":
        return williams_order(seed, block, conditions)
    conds = list(conditions)
    random.Random(f"{seed}/block/{block}").shuffle(conds)
    return conds


def williams_rows(k):
    """Williams design rows for k treatments (indices): row 0 is 0, 1, k-1, 2, k-2, ...; row r adds r mod k. Each index
    takes every position once across the k rows (a Latin square), and for even k every ordered pair of neighbours occurs
    once. For odd k the k mirrored rows form a second square that completes the first-order carry-over balance."""
    first, lo, hi = [0], 1, k - 1
    while len(first) < k:
        first.append(lo)
        lo += 1
        if len(first) < k:
            first.append(hi)
            hi -= 1
    rows = [[(x + r) % k for x in first] for r in range(k)]
    return rows + ([row[::-1] for row in rows] if k % 2 else [])


def williams_order(seed, block, conditions):
    """Block b of a seeded Williams design (independent review r1, finding 15): conditions are mapped to treatment indices
    by a seeded permutation, and the design rows are taken in a seeded random order, square by square, so blocks 1..k use
    every row of the first square once (each condition in each position exactly once) and later blocks continue with the
    mirrored square. The order of any block depends only on (seed, block, conditions)."""
    conds = list(conditions)
    k = len(conds)
    rng = random.Random(f"{seed}/williams")
    labels = conds[:]
    rng.shuffle(labels)
    rows = williams_rows(k)
    squares = [rows[i:i + k] for i in range(0, len(rows), k)]
    order = []
    for sq in squares:
        idx = list(range(len(sq)))
        rng.shuffle(idx)
        order.extend(sq[i] for i in idx)
    row = order[(block - 1) % len(order)]
    return [labels[i] for i in row]


def schedule(seed, blocks, conditions, method="shuffle"):
    """[(block, run_order, condition), ...] for blocks 1..blocks."""
    return [(b, i + 1, c) for b in range(1, blocks + 1) for i, c in enumerate(block_order(seed, b, conditions, method))]
