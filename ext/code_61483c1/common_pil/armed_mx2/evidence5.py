"""TASK-043 Experiment 9 (design mx5-1; plan section 48): per-attempt gates for C0, BW, BWRT, BWREG and BWRTREG (main
stages) and C0, BW (stage IS, core-isolation sessions).

Co-runner: BW and BWRT pass Experiment 4's BW gates, BWREG and BWRTREG Experiment 4's armed BWRH regulator gates at
budget 10000, unchanged (evidence2.co_runner_findings with the Experiment 4 condition; the regulator's run directory is
the attempt's own task043 directory). RT (plan 48.4): the arm's PX4 soft RLIMIT_RTPRIO and thread policies as recorded on
the Pi at GO, and the kernel's RT throttling. Boot state (plan 48.6): classified HERE from the raw fields the Pi recorded
(the Pi never labels it); it must be the stage's state (M0/M1/MX: off) or the IS block's session state, else STOP.
"""
import hashlib
from pathlib import Path

SCHEMA = "mx5-platform-1"
DESIGN_PATH = Path(__file__).with_name("armed_mx5_v1.json")
CO_TABLE = {"BW": "bw", "BWRT": "bw", "BWREG": "reg", "BWRTREG": "reg"}
CO_CONDITION = {"BW": "BW", "BWRT": "BW", "BWREG": "BWRH", "BWRTREG": "BWRH"}
RT_ARMS = ("BWRT", "BWRTREG")
RT_RUNNER_PREFIX = "&& exec prlimit --rtprio=99:99 -- "  # = stage2 RT_PREFIX after the runner's "&& exec "
RT_ENV = {"sched_rt_runtime_us": "950000", "sched_rt_period_us": "1000000"}
SCHED_FIFO, SCHED_RR = 1, 2
WHEN = ("start", "go", "end")


def runner_command_ok(summary, attempt_name, run_mode, rt):
    """Review r2/r3: the recorded runner command equals the canonical one rebuilt from the recorded staged tree, Pi run
    directory and parameters (stage2.runner_command5: the unchanged runner command, with the prlimit prefix directly after
    its `&& exec ` iff the arm is RT); the parameters equal the stage's frozen ones for this run mode and the Pi run
    directory belongs to this attempt."""
    import re
    from common_pil import armed_pi_stage as aps
    from common_pil.armed_mx2 import stage2
    cmd, remote, pi_run = summary.get("runner_command"), summary.get("runner_remote"), summary.get("pi_run")
    params = summary.get("params_applied")
    if not all(isinstance(x, str) and x for x in (cmd, remote, pi_run)) or not isinstance(params, dict):
        return False
    if params != aps.stage_params(run_mode):
        return False
    m = re.fullmatch(re.escape(aps.PI_RUNS) + r"/task043-(?P<att>[a-z0-9]+-b\d\d-[A-Z0-9]+-a\d+)-\d{8}T\d{6}Z", pi_run)
    if not m or m["att"] != attempt_name:
        return False
    # plan 48.16: rebuild from the frozen parameter dict in its own (launch) order; the summary stores params_applied
    # with sorted keys, so rebuilding from it reorders --params-json and never matches the launched command
    return cmd == stage2.runner_command5(remote, run_mode, pi_run, aps.stage_params(run_mode), rt)[-1]


def co_condition(condition):
    """The Experiment 4 condition whose co-runner gates apply (C0 -> C0: no co-runner)."""
    return CO_CONDITION.get(condition, condition)


def check_design(digest, design_path=DESIGN_PATH):
    """The attempt's design SHA-256 must be the mx5-1 design file's."""
    if digest is None or hashlib.sha256(Path(design_path).read_bytes()).hexdigest() != digest:
        raise ValueError("the mx5 design file does not match the attempt's design SHA-256")


def rt_findings(ps, condition, run_mode):
    """(stop, block). RT arms: PX4's soft RLIMIT_RTPRIO 99 (hard 99) and at least one SCHED_FIFO PX4 thread; other arms:
    soft 0 and no SCHED_FIFO/SCHED_RR PX4 thread. Both: the kernel's RT throttling as frozen. Applies to dry runs too
    (PX4 starts and takes its scheduling path before arming)."""
    stop, block = [], []
    if not isinstance(ps, dict):
        return stop, block
    envs = ps.get("rt_env") or {}
    for when in WHEN:  # review r1: at the session's start, at GO and at the end
        env = envs.get(when) if isinstance(envs, dict) else None
        if not isinstance(env, dict) or {k: env.get(k) for k in RT_ENV} != RT_ENV:
            block.append(f"RT throttling at {when} is {env}, not {RT_ENV} (plan 48.4)")
    px4 = ps.get("px4") or {}
    lim = px4.get("rtprio_limit") or {}
    groups = (px4.get("threads") or {}).get("groups") or []
    fifo = sum(g.get("threads", 0) for g in groups if g.get("policy") == SCHED_FIFO)
    rt_any = sum(g.get("threads", 0) for g in groups if g.get("policy") in (SCHED_FIFO, SCHED_RR))
    if condition in RT_ARMS:
        if lim != {"soft": "99", "hard": "99"}:
            block.append(f"RT arm: PX4's RLIMIT_RTPRIO is {lim}, not soft 99 / hard 99")
        if fifo < 1:
            block.append("RT arm: no PX4 thread observed under SCHED_FIFO")
    else:
        if lim.get("soft") != "0":
            block.append(f"non-RT arm: PX4's soft RLIMIT_RTPRIO is {lim.get('soft')}, not 0")
        if rt_any:
            block.append(f"non-RT arm: {rt_any} PX4 thread(s) under a real-time policy")
    return stop, block


def classify_boot_state(raw, design):
    """'off' | 'on' | 'mixed' from the Pi's raw record, by the design's frozen boot_states."""
    if not isinstance(raw, dict):
        return "mixed"
    toks = raw.get("cmdline_isolation_tokens") or []
    for name in ("off", "on"):
        spec = design["boot_states"][name]
        ok = all(not any(t.startswith(a) for t in toks) for a in spec.get("cmdline_absent", []))
        # review r4: the isolation tokens are exactly the frozen set (no extra isolcpus=/irqaffinity=, no duplicates)
        ok &= sorted(toks) == sorted(spec.get("cmdline_present", []))
        ok &= raw.get("default_smp_affinity") == spec["default_smp_affinity"]
        ok &= raw.get("workqueue_cpumask") == spec["workqueue_cpumask"]
        ok &= raw.get("pid1_cpus_allowed") == spec["pid1_cpus_allowed"]
        if "eth_irq_cpus_subset" in spec:
            eth = raw.get("eth_irq_effective_affinity") or {}
            want = set(spec["eth_irq_cpus_subset"])
            ok &= bool(eth) and all(_cpus(v) and _cpus(v) <= want for v in eth.values())
        if ok:
            return name
    return "mixed"


def _cpus(text):
    out = set()
    try:
        for part in str(text).split(","):
            if "-" in part:
                a, b = part.split("-")
                out |= set(range(int(a), int(b) + 1))
            elif part.strip():
                out.add(int(part))
    except ValueError:
        return set()
    return out


def expected_boot_state(design, stage, block):
    cfg = design["stages"][stage]
    if stage == "IS":
        for s in cfg["sessions"]:
            if block in s["blocks"]:
                return s["boot_state"]
        return None
    return cfg.get("boot_state")


def boot_findings(ps, design, stage, block):
    """(stop, block, detail): the boot state recorded at the session's start, at GO and at the end must each be the stage's
    or the IS session's (plan 48.6), with one kernel command line (without the isolation tokens) across the three; the
    detail carries that base SHA-256, which analyse_mx5 requires to be one and the same across every stage."""
    if not isinstance(ps, dict):
        return [], [], {}
    want = expected_boot_state(design, stage, block)
    bs = ps.get("boot_state") or {}
    got = {w: classify_boot_state(bs.get(w) if isinstance(bs, dict) else None, design) for w in WHEN}
    bases = {(bs.get(w) or {}).get("cmdline_base_sha256") if isinstance(bs, dict) else None for w in WHEN}
    detail = {"state": got.get("go"), "cmdline_base_sha256": next(iter(bases)) if len(bases) == 1 else None}
    stop = []
    if want is None or any(v != want for v in got.values()):
        stop.append(f"boot state {got} recorded, {want} required for {stage} block {block} (plan 48.6)")
    if len(bases) != 1 or None in bases:
        stop.append(f"kernel command line base missing or changed within the run: {sorted(map(str, bases))}")
    return stop, [], detail
