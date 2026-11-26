"""Deterministic, block-balanced randomized run order for the TASK-034 matrix.

Each block contains every condition of the stage exactly once, in an order drawn from a seeded RNG that depends
only on (seed, block number), so extending the matrix by more blocks never changes earlier blocks and the order can be
regenerated and audited from the frozen matrix file alone.
"""
import random


def block_order(seed, block, conditions):
    conds = list(conditions)
    random.Random(f"{seed}/block/{block}").shuffle(conds)
    return conds


def schedule(seed, blocks, conditions):
    """[(block, run_order, condition), ...] for blocks 1..blocks."""
    return [(b, i + 1, c) for b in range(1, blocks + 1) for i, c in enumerate(block_order(seed, b, conditions))]
