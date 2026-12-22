"""TASK-043 Experiment 6 (design mx3-1) pilot gates (plan sections 13.4, 14.2, 14.5, 14.7, 15.3), recomputed from
replay-verified attempts and the hash-bound M0 artifacts. `stage2` refuses M1 unless M0 passes, and MX unless M0 and M1
pass. No pilot gate uses the treatment outcome (plan 14.5): P80 versus C0 in M1 is reported only.

M0 (dry run, one block of 7): every slot ACCEPTED (pause lifecycle per pause condition; no pulse), no STOPPED attempt;
  plus the calibration artifact `<M0>/calibration.json` (sig_latency at the fixed clock; 210 pulses per length, the
  first 10 warm-up; stop entry median <= 0.1 ms and max <= 2 ms, resume median <= 0.5 ms and max <= 2 ms, both CPUs)
  and the train bench artifact `<M0>/train_bench.json` (every pause condition's M0 train executed on a disarmed PX4;
  evidence3 train-execution and stopped-time gates pass).
M1 (armed, two blocks of 7): G1 every slot ACCEPTED and no INVALID or STOPPED attempt (so every pause run passed the
  train and stopped-time gates); G2 the per-block P80/P20X4 stopped-time ratio within 0.95-1.05; reported: P80 vs C0.
"""
import json
import statistics
from pathlib import Path

from common_pil.armed_mx2 import design2, evidence2, evidence3

CAL_GATE = {"stop_median_ms": 0.1, "stop_max_ms": 2.0, "resume_median_ms": 0.5, "resume_max_ms": 2.0, "warmup": 10,
            "pulses": 210}


def _stage(root, stage):
    d, digest, spec = design2.load_mx3()
    rows = design2.schedule(d, stage)
    mode = design2.stage_cfg(d, stage)["run_mode"]
    verify = (lambda p, row, n: evidence2.verify_attempt(p, spec, digest, stage, mode, row, n))
    by = design2.read_attempts(root, rows, verify)
    return d, digest, rows, by


REPO = Path(__file__).resolve().parents[2]
PROBE = REPO / "common_pil/armed_mx2/sig_latency.c"


def calibration_gate(path):
    """{passed, per_length, mismatch_ms_per_s, sha256} recomputed from the raw sig_latency lines of the M0 calibration
    artifact, which must come from the committed probe source at the fixed 1.8 GHz clock (impl review r1, M2)."""
    p = Path(path)
    if not p.is_file():
        return {"passed": False, "reason": "no calibration artifact"}
    doc = json.loads(p.read_text())
    if doc.get("probe_source_sha256") != evidence3._sha(PROBE):
        return {"passed": False, "reason": "calibration was not made with the committed sig_latency.c"}
    if not doc.get("fixed_clock"):
        return {"passed": False, "reason": "no fixed-clock record in the calibration artifact"}
    out, ok, rmax = {}, True, 0.0
    for L in ("20", "80"):
        lines = doc.get("runs", {}).get(L) or []
        ident = [x for x in lines if x.get("kind") == "identity"]
        pulses = [x for x in lines if "pulse" in x]
        if len(ident) != 1 or ident[0].get("cpu_khz", [None])[:3] != [1800000] * 3 or len(pulses) != CAL_GATE["pulses"] \
                or [x["pulse"] for x in pulses] != list(range(CAL_GATE["pulses"])) or ident[0].get("pulse_ms") != int(L):
            return {"passed": False, "reason": f"{L} ms: identity/fixed clock/pulse sequence not as frozen"}
        used = pulses[CAL_GATE["warmup"]:]
        rec = {}
        for cpu in (0, 1):
            st = [x[f"cpu{cpu}_stop_entry_us"] / 1000.0 for x in used]
            rs = [x[f"cpu{cpu}_resume_us"] / 1000.0 for x in used]
            r = {"stop_median_ms": statistics.median(st), "stop_max_ms": max(st),
                 "resume_median_ms": statistics.median(rs), "resume_max_ms": max(rs)}
            rec[f"cpu{cpu}"] = r
            rmax = max(rmax, r["resume_max_ms"])
            ok &= all(r[k] <= CAL_GATE[k] for k in ("stop_median_ms", "stop_max_ms", "resume_median_ms", "resume_max_ms"))
        out[L] = rec
    return {"passed": bool(ok), "per_length": out, "gate": CAL_GATE, "mismatch_ms_per_s": 3 * rmax,
            "sha256": evidence3._sha(p)}


def bench_gate(path, digest, m0_rows):
    """Recomputed from the raw bench records (never from stored verdicts): bound to the current design SHA-256 and the
    committed bench sources; every pause condition's M0 slot present with its frozen train; evidence3's train gates
    and the controller's clean resume (impl review r1, M2)."""
    from common_pil.armed_mx2 import m0_extras
    p = Path(path)
    if not p.is_file():
        return {"passed": False, "reason": "no train bench artifact"}
    doc = json.loads(p.read_text())
    if doc.get("design_sha256") != digest:
        return {"passed": False, "reason": "bench made under another design"}
    if doc.get("sources_sha256") != {f: evidence3._sha(REPO / f) for f in m0_extras.BENCH_SOURCES}:
        return {"passed": False, "reason": "bench sources differ from the committed ones"}
    ref, amend = doc.get("controller"), None
    if ref is not None:  # plan 42: the bench names the frozen controller amendment it ran under
        try:
            amend = evidence3.controller_amendment()
        except ValueError as e:
            return {"passed": False, "reason": f"bench controller amendment not verifiable: {e}"}
        if ref != {"id": amend["id"], "sha256": amend["sha256"]}:
            return {"passed": False, "reason": f"bench controller {ref} is not the frozen amendment"}
        ds = doc.get("dstate_check") or {}  # review r4: the plan 42.4 premise checked on the target kernel
        if not ds.get("passed") or ds.get("pi_sources_sha256") != {f: evidence3._sha(REPO / f) for f in m0_extras.DSTATE_SOURCES} \
                or not (ds.get("stopped") or {}).get(str(ds.get("forker_tid"))) == "D" \
                or not all(v == "T" for v in (ds.get("after_child_exit") or {}).values()) \
                or not (isinstance(ds.get("t_returned"), (int, float)) and ds["t_returned"] >= ds.get("t_cont", float("inf"))):
            return {"passed": False, "reason": f"the target kernel D/T check is missing or failed: {ds}"}
    want = {r["slot"]: r["condition"] for r in m0_rows if r["condition"] in evidence3.PAUSE_LENGTH_MS}
    runs = {x.get("slot"): x for x in (doc.get("raw") or {}).get("runs") or []}
    if set(runs) != set(want):
        return {"passed": False, "reason": f"bench slots {sorted(runs)} differ from the M0 pause slots {sorted(want)}"}
    res = {}
    for slot, cond in want.items():
        x = runs[slot]
        entry = evidence3.frozen_train(digest, slot, cond)
        ps = {"train_sha256": x.get("train_sha256"), "pause": x.get("pause") or {},
              "pulse_protocol": [{"cmd": "PULSE_OFF", "t_mono": x.get("pulse_off_t_mono")}]}
        stop, block, detail = evidence3.train_findings(ps, cond, {}, "armed", entry)
        s4, b4, detail["controller"] = evidence3.controller_findings(
            {**ps, "controller": (doc.get("raw") or {}).get("controller")}, cond, {"controller": ref, "pi_sources_sha256": doc.get("pi_sources_sha256")}, "armed", amend,
            kind="bench")
        stop, block = stop + s4, block + b4
        pr = x.get("pause") or {}
        if x.get("safety_stop") or not pr.get("resumed") or pr.get("error") or pr.get("watchdog_exit") != 0:
            stop.append(f"bench safety: {x.get('safety_stop') or pr.get('error')} resumed={pr.get('resumed')} "
                        f"watchdog_exit={pr.get('watchdog_exit')}")
        res[cond] = {"slot": slot, "stop": stop, "block": block, "detail": detail}
    bad = {c: r["stop"] + r["block"] for c, r in res.items() if r["stop"] or r["block"]}
    return {"passed": not bad, "conditions": res, "failures": bad, "sha256": evidence3._sha(p)}


def m0_report(root):
    d, digest, rows, by = _stage(root, "M0")
    acc = {r["slot"]: [x for _, x in by[r["slot"]] if x["status"] == "ACCEPTED"] for r in rows}
    missing = [s for s, a in acc.items() if len(a) != 1]
    stops = [f"{s}-a{n}" for s, lst in by.items() for n, x in lst if x["status"] == "STOPPED"]
    cal = calibration_gate(Path(root) / "calibration.json")
    bench = bench_gate(Path(root) / "train_bench.json", digest, rows)
    try:  # plan 42: attempts and bench under one controller version
        ctl, ctl_ok = evidence3.controller_ref(root), True
    except ValueError as e:
        ctl, ctl_ok = str(e), False
    return {"stage": "M0", "design_sha256": digest,
            "passed": not missing and not stops and cal["passed"] and bench["passed"] and ctl_ok,
            "missing_or_multiple": missing, "stopped": stops, "calibration": cal, "train_bench": bench, "controller": ctl}


def m1_report(root):
    d, digest, rows, by = _stage(root, "M1")
    g = {}
    invalid = [f"{s}-a{n}" for s, lst in by.items() for n, x in lst if x["status"] in ("INVALID", "STOPPED")]
    acc = {}
    for r in rows:
        a = [x for _, x in by[r["slot"]] if x["status"] == "ACCEPTED"]
        acc[(r["block"], r["condition"])] = a[0]["detail"] if len(a) == 1 else None
    g["G1_all_accepted_no_invalid"] = {"passed": all(v is not None for v in acc.values()) and not invalid,
                                       "invalid_or_stopped": invalid}
    try:  # plan 42: M1 under the same controller version as its M0
        c1, c0 = evidence3.controller_ref(root), evidence3.controller_ref(Path(root).parent / "M0")
        g["G0_one_controller_version"] = {"passed": c1 == c0, "M1": c1, "M0": c0}
    except ValueError as e:
        g["G0_one_controller_version"] = {"passed": False, "error": str(e)}
    if not (g["G1_all_accepted_no_invalid"]["passed"] and g["G0_one_controller_version"]["passed"]):
        return {"stage": "M1", "design_sha256": digest, "passed": False, "gates": g, "note": "G2 not evaluated"}
    stop, ratios = evidence3.block_ratio_findings(rows, by)
    g["G2_block_ratio_P80_over_P20X4"] = {"passed": not stop, "ratios": ratios, "violations": stop}
    blocks = sorted({b for b, _ in acc})
    reported = {"P80_vs_C0_rmse_m": {b: [acc[(b, "P80")]["outcome"].get("rmse_m"), acc[(b, "C0")]["outcome"].get("rmse_m")]
                                     for b in blocks},
                "train": {f"b{b}-{c}": acc[(b, c)].get("train") for b in blocks for c in evidence3.PAUSE_LENGTH_MS}}
    return {"stage": "M1", "design_sha256": digest, "passed": all(v["passed"] for v in g.values()), "gates": g,
            "reported_not_gated": reported}


def write(report, root):
    p = Path(root) / f"pilot_report_{report['stage']}.json"
    p.write_text(json.dumps(report, indent=1, sort_keys=True, default=str) + "\n")
    return p
