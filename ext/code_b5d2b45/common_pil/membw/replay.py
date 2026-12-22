#!/usr/bin/env python3
"""Deterministic replay of a cw-1.4.0 manifest's MB1 block from its raw log (TASK-034).

Recomputes delivered-load metrics and the independent-reference checksums from `co_runner/mb_events.jsonl` and reports
every difference from the committed manifest. Any difference means manifest and raw evidence disagree.
Usage: python3 -m common_pil.membw.replay <manifest.json> <run_dir>
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

from common_pil.membw import experiment as mbx
from common_pil.membw import metrics as mbm
from common_pil.membw import registry


def replay(manifest, run_dir, spec=None):
    spec = spec or mbx.spec()
    exp = manifest.get("experiment") or {}
    diffs = []
    if exp.get("matrix_id") in mbx.PC_DESIGNS:
        # PC3 has no co-runner log. Its positive-control evidence must still
        # replay from the immutable, independently copied Pi-side result.
        path = Path(run_dir) / "target/result.json"
        try:
            raw = path.read_bytes()
            target = json.loads(raw)
            artifacts = [a for a in manifest.get("source_artifacts", []) if a.get("name") == "target/result.json"]
            if len(artifacts) != 1 or artifacts[0]["sha256"] != hashlib.sha256(raw).hexdigest():
                diffs.append("target/result.json SHA-256 differs from the manifest")
            if target.get("positive_control") != exp.get("platform", {}).get("positive_control"):
                diffs.append("positive-control pulse evidence differs from target/result.json")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            diffs.append(f"PC3 source result unusable: {exc}")
    if exp.get("matrix_id") in mbx.CLOCK_DESIGNS:  # mb-5: the PX4-core PMU summary must replay from its raw log
        from common_pil.memreg import pmu_metrics
        pmu = exp["platform"].get("px4_pmu") or {}
        log = Path(run_dir) / "pmu" / "px4_pmu.txt"
        win = spec["analysis_window"]
        again = pmu_metrics.summary(log if log.is_file() else None, pmu.get("start_offset_s"), pmu.get("source_sha256"),
                                    pmu.get("probe_returncode"), win["warmup_s"], win["measure_s"])
        # The invocation, binary hash and run directory are taken from the hash-bound target/result.json (checked above
        # against the manifest's source artifact), not copied from the manifest (review r4, finding 7).
        try:
            tpmu = json.loads((Path(run_dir) / "target/result.json").read_text()).get("px4_pmu") or {}
        except (OSError, ValueError):
            tpmu = {}
        again["argv"] = [str(x) for x in tpmu.get("argv") or []]
        again["binary_sha256"] = tpmu.get("binary_sha256")
        again["run_dir"] = tpmu.get("run_dir")
        if json.loads(json.dumps(again)) != pmu:
            diffs.append("PX4-core PMU summary differs from a replay of the raw probe log")
        named = {a["name"]: a["sha256"] for a in manifest.get("source_artifacts", [])}.get("pmu/px4_pmu.txt")
        if pmu.get("present") and named != pmu.get("log_sha256"):
            diffs.append("manifest source_artifacts do not name the PMU probe log")
    if exp.get("matrix_id") in registry.HOST_TIMING_DESIGNS:  # mb-7: host plant timing must replay from events.jsonl
        from common_pil.membw import host_timing as hostt
        ht = exp["platform"].get("host_timing") or {}
        win = spec["analysis_window"]
        try:
            again = hostt.host_timing(Path(run_dir) / "events.jsonl", win["warmup_s"], win["measure_s"])
        except (OSError, ValueError, KeyError) as exc:
            again = {"error": str(exc)}
        if json.loads(json.dumps(again)) != ht:
            diffs.append("host_timing record differs from a replay of events.jsonl")
        named = {a["name"]: a["sha256"] for a in manifest.get("source_artifacts", [])}.get("events.jsonl")
        if named is None or named != ht.get("events_sha256"):
            diffs.append("manifest source_artifacts do not bind the events.jsonl the host_timing record was built from")
    from common_pil import hostclock
    if exp.get("matrix_id") in hostclock.HOSTCLOCK_DESIGNS:  # plan 49.12 (review r1): the host-clock record replays too
        hc = exp["platform"].get("host_clock") or {}
        try:
            again = hostclock.host_clock_record(Path(run_dir) / "events.jsonl")
        except (OSError, ValueError, KeyError) as exc:
            again = {"error": str(exc)}
        if json.loads(json.dumps(again)) != hc:
            diffs.append("host_clock record differs from a replay of events.jsonl")
        named = {a["name"]: a["sha256"] for a in manifest.get("source_artifacts", [])}.get("events.jsonl")
        if named is None or named != hc.get("events_sha256"):
            diffs.append("manifest source_artifacts do not bind the events.jsonl the host_clock record was built from")
        bound = {a["name"]: a["sha256"] for a in manifest.get("source_artifacts", [])}.get(hostclock.BRACKET_FILE)
        if bound is None or bound != (hc.get("bracket") or {}).get("sha256"):  # plan 49.14: the bracket file is bound
            diffs.append("manifest source_artifacts do not bind the host_clock bracket file the record was built from")
        try:  # review r2/r3: the GO/READY alignment replays from target/result.json, whose bytes the manifest must bind
            raw = (Path(run_dir) / "target/result.json").read_bytes()
            arts = [a for a in manifest.get("source_artifacts", []) if a.get("name") == "target/result.json"]
            if len(arts) != 1 or arts[0].get("sha256") != hashlib.sha256(raw).hexdigest():
                diffs.append("target/result.json SHA-256 differs from the manifest (go_alignment source)")
            again = hostclock.go_alignment(json.loads(raw))
        except (OSError, ValueError, TypeError, OverflowError) as exc:
            again = {"error": str(exc)}
        if json.loads(json.dumps(again)) != exp["platform"].get("go_alignment"):
            diffs.append("go_alignment record differs from a replay of target/result.json")
    if exp.get("matrix_id") in registry.RT_DESIGNS:  # TASK-043 mb-10: the RT record must replay from its raw sources
        from common_pil.rt import rt_evidence
        win = spec["analysis_window"]
        try:
            target = json.loads((Path(run_dir) / "target/result.json").read_text())
            again = rt_evidence.rt_block(target, Path(run_dir) / "rt" / "rtwd.jsonl", Path(run_dir) / "events.jsonl",
                                         win["warmup_s"], win["measure_s"])
        except (OSError, ValueError, KeyError, StopIteration) as exc:
            again = {"error": str(exc)}
        if json.loads(json.dumps(again)) != exp["platform"].get("rt"):
            diffs.append("RT record differs from a replay of target/result.json, rt/rtwd.jsonl and events.jsonl")
        named = {a["name"]: a["sha256"] for a in manifest.get("source_artifacts", [])}
        if named.get("rt/rtwd.jsonl") != (exp["platform"].get("rt") or {}).get("watchdog", {}).get("log_sha256"):
            diffs.append("manifest source_artifacts do not bind the safety-watchdog log")
    co = exp.get("co_runner")
    if co is None:
        return diffs  # C0/PC3 have no co-runner block; flight side is replayed by analysis
    if co.get("kind") == "app":  # TASK-041 realistic workload: its throughput metrics must replay from its raw log
        from common_pil.memreg import app_metrics
        name = {"vid": "vid_progress.txt", "img": "img_events.jsonl"}[co["mode"]]
        path = Path(run_dir) / "co_runner" / name
        try:
            win = spec["analysis_window"]
            again = app_metrics.metrics(co["mode"], path, mbx.apps_spec()["workloads"][co["mode"]]["nominal_fps"],
                                        int(win["warmup_s"]), int(win["measure_s"]))
        except (OSError, ValueError, KeyError, IndexError) as exc:
            return diffs + [f"raw {co['mode']} log unusable: {exc}"]
        if json.loads(json.dumps(again)) != co.get("metrics"):
            diffs.append(f"{co['id']} metrics differ from a replay of the raw log")
        if {a["name"]: a["sha256"] for a in co["source_artifacts"]}.get(f"co_runner/{name}") != again["log_sha256"]:
            diffs.append(f"manifest source_artifacts do not name the {co['id']} log")
        return diffs + _replay_regulator(co, run_dir, spec) + _replay_quota(co, run_dir)
    if co.get("kind") == "burst":  # TASK-043 mb-9: the whole burst block must replay from the raw mb1b log
        return diffs + _replay_burst(co, exp, run_dir, spec) + _replay_regulator(co, run_dir, spec) + _replay_quota(co, run_dir)
    try:
        log = mbm.load_log(Path(run_dir) / "co_runner" / "mb_events.jsonl")
    except (OSError, mbm.MbLogError) as exc:
        return [f"raw co-runner log unusable: {exc}"]
    if log.sha256 != co["log_sha256"]:
        diffs.append("raw log SHA-256 differs from the manifest")
    if {a["name"]: a["sha256"] for a in co["source_artifacts"]}.get("co_runner/mb_events.jsonl") != log.sha256:
        diffs.append("manifest source_artifacts do not name this log")
    if json.loads(json.dumps(mbm.extract_metrics(log, spec))) != co["metrics"]:
        diffs.append("metrics differ from a replay of the raw log")
    c = mbm.verify_checksums(log, spec)
    for key in ("threads_checked", "mismatches", "reference_impl_sha256"):
        if c[key] != co["correctness"][key]:
            diffs.append(f"correctness.{key}: replay {c[key]!r} vs manifest {co['correctness'][key]!r}")
    if log.header["threads"] != co["threads"] or log.header["mode"] != co["mode"]:
        diffs.append("threads/mode differ between log header and manifest")
    return diffs + _replay_regulator(co, run_dir, spec) + _replay_quota(co, run_dir)


def _replay_burst(co, exp, run_dir, spec):
    """TASK-043 mb-9: metrics, checksums, header gate results and the log binding of a burst block, from mb_events.jsonl."""
    from common_pil.membw import burst_metrics as bm
    try:
        log = bm.load_log(Path(run_dir) / "co_runner" / "mb_events.jsonl")
    except (OSError, bm.BurstLogError) as exc:
        return [f"raw mb1b log unusable: {exc}"]
    diffs = []
    if log.sha256 != co["log_sha256"]:
        diffs.append("raw log SHA-256 differs from the manifest")
    if {a["name"]: a["sha256"] for a in co["source_artifacts"]}.get("co_runner/mb_events.jsonl") != log.sha256:
        diffs.append("manifest source_artifacts do not name this log")
    if json.loads(json.dumps(bm.extract_metrics(log, spec["analysis_window"]))) != co["metrics"]:
        diffs.append("burst metrics differ from a replay of the raw log")
    c = bm.verify_checksums(log)
    for key in ("threads_checked", "mismatches", "reference_impl_sha256"):
        if c[key] != co["correctness"][key]:
            diffs.append(f"correctness.{key}: replay {c[key]!r} vs manifest {co['correctness'][key]!r}")
    plc = mbx.placements(exp["matrix_id"])[mbx.condition_table(exp["matrix_id"])[exp["condition"]][2]]
    seed = bm.block_seed(exp["stage"], exp["block"], exp["matrix_id"])
    if bm.header_errors(log, seed, mbx.burst_duration_s(spec), co["threads"], plc) != co["header_errors"]:
        diffs.append("burst header gate results differ from a replay of the raw log")
    if log.header["threads"] != co["threads"] or co["mode"] != "burst":
        diffs.append("threads/mode differ between log header and manifest")
    # review r1: the Pi's co-runner record (lifecycle, build, self-test) is bound by hash and must agree with the manifest
    path = Path(run_dir) / "co_runner" / "co_runner_result.json"
    try:
        raw = path.read_bytes()
        rec = json.loads(raw)
    except (OSError, ValueError) as exc:
        return diffs + [f"co_runner_result.json unusable: {exc}"]
    if {a["name"]: a["sha256"] for a in co["source_artifacts"]}.get("co_runner/co_runner_result.json") \
            != hashlib.sha256(raw).hexdigest():
        diffs.append("manifest source_artifacts do not bind co_runner_result.json")
    build = rec.get("build") or {}
    life = {"selftest_pass": bool(rec.get("selftest_pass")), "clean_exit": bool(rec.get("clean_exit")),
            "returncode": rec.get("returncode"), "teardown_error": rec.get("teardown_error")}
    if life != co["lifecycle"] or build.get("source_sha256") != co["source_sha256"] \
            or build.get("binary_sha256") != co["binary_sha256"] or " ".join(build.get("flags") or []) != co["compiler_flags"]:
        diffs.append("lifecycle or build record differs between co_runner_result.json and the manifest")
    if rec.get("log_sha256") != log.sha256 or rec.get("seed") != co["seed_expected"]:
        diffs.append("co_runner_result.json names another log or seed")
    return diffs


def _replay_regulator(co, run_dir, spec):
    """mb-5 regulated conditions: the regulator metrics must replay from their own raw log (empty list = reproduced)."""
    if "regulator" not in co:
        return []
    from common_pil.memreg import metrics as rgm
    reg, diffs = co["regulator"], []
    try:
        rlog = rgm.load_log(Path(run_dir) / "co_runner" / "memreg_log.csv")
    except (OSError, ValueError, KeyError, IndexError) as exc:
        return [f"raw regulator log unusable: {exc}"]
    if rlog.sha256 != reg.get("log_sha256"):
        diffs.append("raw regulator log SHA-256 differs from the manifest")
    if {a["name"]: a["sha256"] for a in co["source_artifacts"]}.get("co_runner/memreg_log.csv") != rlog.sha256:
        diffs.append("manifest source_artifacts do not name the regulator log")
    win = spec["analysis_window"]
    off = reg.get("first_period_offset_s")
    again = json.loads(json.dumps(rgm.window_metrics(rlog, off if off is not None else 0.0, win["warmup_s"], win["measure_s"])))
    if again != reg.get("metrics"):
        diffs.append("regulator metrics differ from a replay of the raw regulator log")
    return diffs


def _replay_quota(co, run_dir):
    """mb-6 CPU-quota conditions: the quota record must rebuild from the hash-bound co_runner_result.json."""
    if "cpu_quota" not in co:
        return []
    path = Path(run_dir) / "co_runner" / "co_runner_result.json"
    try:
        raw = path.read_bytes()
        pi = json.loads(raw)
    except (OSError, ValueError) as exc:
        return [f"co-runner result unusable for the quota replay: {exc}"]
    diffs = []
    if {a["name"]: a["sha256"] for a in co["source_artifacts"]}.get("co_runner/co_runner_result.json") != hashlib.sha256(raw).hexdigest():
        diffs.append("co_runner_result.json SHA-256 differs from the manifest source_artifacts")
    if json.loads(json.dumps(mbx.quota_block(pi.get("cpu_quota") or {}))) != co["cpu_quota"]:
        diffs.append("cpu_quota record differs from a rebuild from co_runner_result.json")
    return diffs


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("manifest")
    ap.add_argument("run_dir")
    a = ap.parse_args()
    diffs = replay(json.loads(Path(a.manifest).read_text()), a.run_dir)
    for d in diffs:
        print(f"replay: {d}", file=sys.stderr)
    print("replay: MB1 block reproduced from raw log" if not diffs else "replay: MISMATCH")
    return 1 if diffs else 0


if __name__ == "__main__":
    sys.exit(main())
