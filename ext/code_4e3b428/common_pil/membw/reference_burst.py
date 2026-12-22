"""Independent reference for the burst co-runner mb1b (TASK-043 Experiment 5; plan sections 16.1 and 17.4, 17.7).

- cycle_starts_rel_us(seed, duration_s): the burst cycle boundaries (relative to t0, us) that mb1b must log, regenerated
  from the seed alone (xorshift64*, written from the specification in mb1_burst.c's header);
- checksums(t): the final per-thread (stream_sum64, stream_xor32, compute_sum64, compute_xor32), through MB1's reference
  (same seeds, kernel and array sizes; the triad is idempotent).
"""
from common_pil.membw import reference as mb1ref

M64 = (1 << 64) - 1
CYCLE_MIN_US, CYCLE_MAX_US = 92300, 102300
STREAM_ELEMS, COMPUTE_ELEMS = 8388608, 1024


def _xorshift64s(state):
    state ^= state >> 12
    state = (state ^ (state << 25)) & M64
    state ^= state >> 27
    return state, (state * 0x2545F4914F6CDD1D) & M64


def cycles(seed, duration_s):
    """(phase_us, [cycle start rel us], [cycle length us]) exactly as mb1b computes them."""
    if seed <= 0:
        raise ValueError("seed must be > 0")
    n = (duration_s * 1_000_000_000) // (CYCLE_MIN_US * 1000) + 3
    span = CYCLE_MAX_US - CYCLE_MIN_US + 1
    st, lens = seed & M64, []
    for _ in range(n):
        st, r = _xorshift64s(st)
        lens.append(CYCLE_MIN_US + r % span)
    st, r = _xorshift64s(st)
    phase = r % lens[0]
    starts = [-phase]
    for k in range(1, n):
        starts.append(starts[-1] + lens[k - 1])
    return phase, starts, lens


def checksums(t):
    p = mb1ref.load_spec()["params"]
    s1, x1 = mb1ref.triad_checksum(p, t, STREAM_ELEMS)
    s2, x2 = mb1ref.triad_checksum(p, t, COMPUTE_ELEMS)
    return {"stream_sum64": s1, "stream_xor32": x1, "compute_sum64": s2, "compute_xor32": x2}
