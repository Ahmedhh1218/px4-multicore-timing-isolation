"""TASK-043 Experiment 6 (design mx3-1): the per-attempt train gates (plan sections 13.3, 14.1, 14.4, 14.8).

Called by evidence2.classify for attempts whose stage summary says design_version mx3-1. Pure functions of the attempt's
files, the design file (bound to the attempt by its SHA-256) and the frozen train file (bound by the design's pin).

Gates (a violation makes the run INVALID unless stated):
- the Pi's platform session and pause record carry the slot's frozen train SHA-256 (else STOP: wrong train);
- train execution: the executed pulses are the train's prefix (indices 0..k-1, scheduled times and lengths as frozen);
  every executed pulse was eligible under the deadline rule and started before PULSE_OFF; no clearly eligible pulse is
  missing (10 ms tolerance band at the deadline and PULSE_OFF boundaries); each started 0-5 ms after its scheduled time;
  each commanded interval is within [L, L + 2] ms, except a final pulse cut by PULSE_OFF;
- stopped time: over the E complete windows (every scheduled pulse executed in full), the commanded stopped time per
  window is within +/- 2.5 % of nominal and the pulse count is exact; E >= 1.
The phase residues (mod 4 ms and 10 ms) of the executed starts are recorded as a descriptive diagnostic.
"""
import hashlib
import json
from pathlib import Path

from common_pil.armed_mx2 import trains3

SCHEMA = "mx3-platform-1"
DESIGN_PATH = Path(__file__).with_name("armed_mx3_v1.json")
PAUSE_LENGTH_MS = {"P40": 40, "P50": 50, "P60": 60, "P70": 70, "P80": 80, "P20X4": 20}
NOMINAL_MS_PER_WINDOW = {"P40": 40, "P50": 50, "P60": 60, "P70": 70, "P80": 80, "P20X4": 80}
PER_WINDOW = {"P40": 1, "P50": 1, "P60": 1, "P70": 1, "P80": 1, "P20X4": 4}
LATE_MAX_MS, LONG_MAX_MS, RATE_TOL, BAND_S = 5.0, 2.0, 0.025, 0.010
MARGIN_S = 0.05  # = pause.PauseController.SAFETY_MARGIN_S (the deadline rule)
BLOCK_RATIO = (0.95, 1.05)
PRE_SNAPSHOT_MS = 3.0  # = pause.TrainPauseController.PRE_SNAPSHOT_S (plan 42)
# Plan 42 (review r1, B3): the controller amendment mx3-1/c2 (FastObserver, SCHED_FIFO controller, stop rule T_or_D,
# no diagnostics) is a frozen file bound here by SHA-256; attempts made under it name it in their stage summary and on the
# Pi. None until the amendment is frozen: stage2 refuses `--controller c2` until then.
CONTROLLER_FILE = Path(__file__).with_name("controller_mx3_c2.json")
CONTROLLER_SHA256 = "d1cf3b1153782b02bfbc5fec940b4b43dc821b961579e3911d6303eb260eda80"  # mx3-1/c2, frozen 2026-12-10 (plan 42, Codex r6 READY)
CONTROLLER_SOURCES = ("common_pil/armed_mx2/pause.py", "common_pil/armed_mx2/pi_session2.py",
                      "common_pil/armed_mx2/train_bench_pi.py")
# Plan 43: the frozen controller amendments by name. Each binds one design; c4 (Experiment 8, mx4-1) carries c2's
# controller block. A pinned SHA-256 of None means "not frozen": stage2 then refuses the amendment. Attempts made under an
# amendment are verified against the source hashes the amendment pins and the Pi recorded (never the current files), so
# c2's evidence (exp6c) stays verifiable after pi_session2.py changed for c4.
CONTROLLER4_FILE = Path(__file__).with_name("controller_mx4_c4.json")
CONTROLLER4_SHA256 = "1ffad5b7d07b9038197c0763254180b3de8fb01c47e8837b6e0a418df67cb2d7"  # mx4-1/c4, frozen 2026-12-11 (plan 43, Codex r3 READY)
# Plan 45: controller amendment mx4-1/c5 (Experiment 8 after its attempt-1 M1 stop): c4's controller with the two
# per-pulse procfs reads in single C calls (pause5.TrainPauseController5, scan5.c). c4 stays registered so its attempt-1
# records remain verifiable; Experiment 8 runs under MX4_AMENDMENT only.
CONTROLLER5_FILE = Path(__file__).with_name("controller_mx4_c5.json")
CONTROLLER5_SHA256 = "5264b62237e6ebe5564bc6f242f7c39afd30307f9a0e7d2591f2502148541ea2"  # mx4-1/c5 (plan 45)
# Plan 47: controller amendment mx4-1/c6 (Experiment 8 after its attempt-3 M1 stop): c5 with robust post-SIGCONT
# resume verification and enable/end provenance retries (pause6.TrainPauseController6). c5 stays registered (exp8b,
# exp8c records); Experiment 8 runs under MX4_AMENDMENT only.
CONTROLLER6_FILE = Path(__file__).with_name("controller_mx4_c6.json")
CONTROLLER6_SHA256 = "f72bf1a828c7bfb2054998936c8da909054814e140e7dd471430140b9f0561cb"  # mx4-1/c6 (plan 47): pinned at its freeze
CONTROLLER6_SHA256_REPO = CONTROLLER6_SHA256  # the committed file's pin (tests patch CONTROLLER6_SHA256 with final copies)
# Plan 43 (review r2): the controller contract every frozen amendment must state exactly (= c2's block); c5 its own.
CONTROLLER_CONTRACT = {"class": "pause.TrainPauseController", "observer": "FastObserver",
                       "rt": {"policy": "SCHED_FIFO", "priority": 10, "cpus": [2]}, "switch_interval_s": 0.0005,
                       "stop_rule": "T_or_D", "diagnose": False}
CONTROLLER5_CONTRACT = {**CONTROLLER_CONTRACT, "class": "pause5.TrainPauseController5", "observer": "C5Observer",
                        "procfs_reads": "scan5.c (one C call per provenance scan and per snapshot)"}
CONTROLLER6_CONTRACT = {**CONTROLLER5_CONTRACT, "class": "pause6.TrainPauseController6",
                        "resume_verification": "C5Observer, incomplete snapshots retried every 2 ms for up to 1.0 s; "
                                               "end-of-train provenance retried every 10 ms for up to 1.0 s; pidfd checked around every resume read (plan 47)"}
C5_SOURCES = ("common_pil/armed_mx2/pause.py", "common_pil/armed_mx2/pi_session2.py",
              "common_pil/armed_mx2/train_bench_pi.py", "common_pil/armed_mx2/pause5.py", "common_pil/armed_mx2/scan5.c",
              "common_pil/armed_mx2/train_bench5_pi.py")
C6_SOURCES = (*C5_SOURCES, "common_pil/armed_mx2/pause6.py", "common_pil/armed_mx2/train_bench6_pi.py",
              "common_pil/armed_mx2/c6_freeze.py")
C_CLASSES = ("pause5.TrainPauseController5", "pause6.TrainPauseController6")  # the classes that run the scan5 library
AMENDMENTS = {"c2": {"file": CONTROLLER_FILE, "design": "mx3-1", "id": "mx3-1/c2", "contract": CONTROLLER_CONTRACT,
                     "sources": CONTROLLER_SOURCES,
                     "by_kind": {"attempt": CONTROLLER_SOURCES[:2], "bench": CONTROLLER_SOURCES}},
              "c4": {"file": CONTROLLER4_FILE, "design": "mx4-1", "id": "mx4-1/c4", "contract": CONTROLLER_CONTRACT,
                     "sources": CONTROLLER_SOURCES,
                     "by_kind": {"attempt": CONTROLLER_SOURCES[:2], "bench": CONTROLLER_SOURCES}},
              "c5": {"file": CONTROLLER5_FILE, "design": "mx4-1", "id": "mx4-1/c5", "contract": CONTROLLER5_CONTRACT,
                     "sources": C5_SOURCES,
                     "by_kind": {"attempt": (C5_SOURCES[0], C5_SOURCES[1], C5_SOURCES[3], C5_SOURCES[4]),
                                 "bench": (C5_SOURCES[0], C5_SOURCES[3], C5_SOURCES[4], C5_SOURCES[5])}},
              "c6": {"file": CONTROLLER6_FILE, "design": "mx4-1", "id": "mx4-1/c6", "contract": CONTROLLER6_CONTRACT,
                     "sources": C6_SOURCES,
                     "by_kind": {"attempt": (C6_SOURCES[0], C6_SOURCES[1], C6_SOURCES[3], C6_SOURCES[4], C6_SOURCES[6],
                                             C6_SOURCES[8]),
                                 "bench": (C6_SOURCES[0], C6_SOURCES[3], C6_SOURCES[4], C6_SOURCES[5], C6_SOURCES[6],
                                           C6_SOURCES[7], C6_SOURCES[8])}}}
CURRENT = {"mx3-1": "c2", "mx4-1": "c6"}  # the amendment each design runs under now (plan 47: mx4-1 -> c6)
MX4_AMENDMENT = CURRENT["mx4-1"]
NAME_BY_ID = {v["id"]: k for k, v in AMENDMENTS.items()}


def amendment_sha256(name):
    return {"c2": CONTROLLER_SHA256, "c4": CONTROLLER4_SHA256, "c5": CONTROLLER5_SHA256, "c6": CONTROLLER6_SHA256}[name]


def amendment_for_design(design):
    """The name of the amendment a design runs under now (mx3-1 -> c2, mx4-1 -> c6)."""
    return CURRENT[design]
# the sources each kind of record must show, staged and hashed on the Pi, equal to the amendment's pins (review r2, M3)
CONTROLLER_SOURCES_BY_KIND = AMENDMENTS["c2"]["by_kind"]


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def frozen_train(digest, slot, condition, design_path=DESIGN_PATH):
    """The slot's frozen train entry; the design file must hash to `digest` and the train file to the design's pin."""
    if digest is None or _sha(design_path) != digest:
        raise ValueError("the mx3 design file does not match the attempt's design SHA-256")
    d = json.loads(Path(design_path).read_text())
    tf = Path(design_path).parents[2] / d["trains"]["file"]
    if d["trains"].get("file_sha256") is None or _sha(tf) != d["trains"]["file_sha256"]:
        raise ValueError("the train file is missing, unpinned or differs from the design's pin")
    entry = json.loads(tf.read_text())["slots"].get(slot)
    if entry is None or entry["condition"] != condition:
        raise ValueError(f"no frozen train for {slot} / {condition}")
    if trains3.train_sha256(entry["train"]) != entry["sha256"] or entry["train"] != trains3.train(slot, condition):
        raise ValueError(f"the frozen train of {slot} does not reproduce from the generator")
    return entry


def controller_amendment(path=None, expected_sha256=None, name="c2"):
    """A frozen controller amendment (c2 by default): {"id", "sha256", "doc"}. Raises ValueError unless the file is
    FROZEN, hashes to the pinned SHA-256 (the amendment's pin unless `expected_sha256` is given, for tests) and binds the
    amendment's design."""
    path = AMENDMENTS[name]["file"] if path is None else path
    want = amendment_sha256(name) if expected_sha256 is None else expected_sha256
    if want is None:
        raise ValueError(f"the controller amendment {name} is not frozen (no pinned SHA-256)")
    if _sha(path) != want:
        raise ValueError("the controller amendment file differs from its pinned SHA-256")
    doc = json.loads(Path(path).read_text())
    if doc.get("status") != "FROZEN":
        raise ValueError("the controller amendment is not FROZEN")
    if set(doc.get("sources_sha256") or {}) != set(AMENDMENTS[name]["sources"]):
        raise ValueError("the controller amendment does not pin every controller source")
    if doc.get("design_version") != AMENDMENTS[name]["design"]:
        raise ValueError(f"the controller amendment binds {doc.get('design_version')}, not {AMENDMENTS[name]['design']}")
    if doc.get("id") != AMENDMENTS[name]["id"] or doc.get("controller") != AMENDMENTS[name]["contract"]:
        raise ValueError(f"the controller amendment {doc.get('id')} does not state the frozen controller contract")
    if name == "c6":  # plan 47, reviews r1-r2: no provisional freeze record (c6_freeze, the same rule as on the Pi)
        from common_pil.armed_mx2 import c6_freeze
        problem = c6_freeze.freeze_record_problem(doc)
        if problem:
            raise ValueError(f"the c6 amendment's freeze record is not final: {problem}")
    if AMENDMENTS[name]["contract"]["class"] in C_CLASSES:  # plan 45/47: the pinned C library build
        b = doc.get("build") or {}
        if set(b) != {"target", "source_sha256", "library_sha256", "cflags", "compiler"} \
                or b["source_sha256"] != doc["sources_sha256"].get("common_pil/armed_mx2/scan5.c") \
                or b["cflags"] != "-O2 -Wall -Wextra -Werror -shared -fPIC" or len(b.get("library_sha256") or "") != 64 \
                or b["target"] != "pi4":
            raise ValueError(f"the {name} amendment does not pin its scan5 library build: {b}")
    return {"id": doc["id"], "sha256": want, "doc": doc}


def controller_findings(ps, condition, summary, run_mode, amendment=None, kind="attempt", pause_conditions=None):
    """(stop, block, detail) for the controller rule of one attempt (plan 42, review r1 B3/M1). `amendment` is the
    frozen amendment the attempt claims (from its stage summary, verified by the caller), or None for the plan-38
    controller (stop rule all_T: no pulse may be verified with a thread in D)."""
    stop, block, detail = [], [], {}
    if not isinstance(ps, dict) or condition not in (PAUSE_LENGTH_MS if pause_conditions is None else pause_conditions):
        return stop, block, detail
    rec = ps.get("pause") or {}
    pulses = rec.get("pulses") or []
    claimed = summary.get("controller")
    if amendment is None:
        if claimed is not None or ps.get("controller") is not None:
            stop.append("a controller amendment is named but not verified")
        if rec.get("stop_rule", "all_T") != "all_T" or any(p.get("verified_with_d") for p in pulses):
            stop.append("a stop rule other than all_T was used without the controller amendment")
        detail["rule"] = "all_T"
        return stop, block, detail
    ctl = amendment["doc"]["controller"]
    ref = {"id": amendment["id"], "sha256": amendment["sha256"]}
    if claimed != ref or ps.get("controller") != ref:
        stop.append(f"controller amendment mismatch: summary {claimed}, Pi {ps.get('controller')}, frozen {ref}")
        return stop, block, detail
    # attempt: the staged tree hashed on the Pi (stage_hashes); bench: the bench files hashed on the Pi (pi_sources_sha256)
    hashes = (summary.get("stage_hashes") if kind == "attempt" else summary.get("pi_sources_sha256")) or {}
    src = amendment["doc"].get("sources_sha256") or {}
    name = NAME_BY_ID.get(amendment["id"])
    by_kind = AMENDMENTS[name]["by_kind"] if name else CONTROLLER_SOURCES_BY_KIND
    bad = [f for f in by_kind[kind] if hashes.get(f) is None or hashes.get(f) != src.get(f)]
    if bad:
        stop.append(f"controller sources not recorded on the Pi or not as pinned by the amendment: {bad}")
    if ctl.get("class") in C_CLASSES:  # plan 45/47: the C library the controller ran
        lib, pin = rec.get("c5") or {}, amendment["doc"].get("build") or {}
        keys = ("target", "source_sha256", "library_sha256", "cflags", "compiler")
        if not pin or {k: lib.get(k) for k in keys} != {k: pin.get(k) for k in keys}:
            stop.append(f"the c5 controller record does not show the pinned scan5 build: ran {lib}, pinned {pin}")
        if not str((rec.get("observer") or {}).get("kind", "")).startswith("C5Observer"):
            stop.append(f"the c5 controller ran observer {rec.get('observer')}, not C5Observer")
    if ctl.get("class") == "pause6.TrainPauseController6":  # plan 47: the c6 parameters as frozen
        want6 = {"resume_verify_s": 1.0, "resume_retry_s": 0.002, "provenance_window_s": 1.0, "provenance_retry_s": 0.01}
        if {k: (rec.get("c6") or {}).get(k) for k in want6} != want6:
            stop.append(f"the c6 controller record does not show the frozen c6 parameters: {rec.get('c6')}")
    if rec.get("stop_rule") != ctl["stop_rule"] or rec.get("diagnose") is not False:
        stop.append(f"controller ran stop_rule={rec.get('stop_rule')} diagnose={rec.get('diagnose')}, not as frozen")
    if any("lag_probe" in p for p in pulses):
        stop.append("a diagnostic probe ran in an evidence attempt")
    if run_mode == "dry-run":
        detail["rule"] = ctl["stop_rule"]
        return stop, block, detail
    rt = rec.get("realtime") or {}
    if {k: rt.get(k) for k in ("policy", "priority", "cpus")} != ctl["rt"]:
        block.append(f"controller real-time record {rt} differs from {ctl['rt']}")
    prov = rec.get("provenance") or {}
    for when in ("enable", "end"):
        if pulses and not (prov.get(when) or {}).get("ok"):
            block.append(f"T_or_D provenance check at {when} missing or failed: {prov.get(when)}")
    # review r3: a pulse verified with a thread in D needs complete provenance scans immediately before its SIGSTOP and
    # after its SIGCONT and a clean pre-SIGSTOP snapshot; the controller withholds T_or_D otherwise, so any such pulse
    # here is a contradiction. Every pulse must carry both scan records (a found tracer/child is a SafetyStop).
    def pre_ok(p):  # review r4: the snapshot read must lie inside the last PRE_SNAPSHOT_MS before due, ending before it
        ps_ = p.get("pre_snapshot") or {}
        return bool(ps_.get("ok")) and isinstance(ps_.get("start_ms"), (int, float)) and isinstance(
            ps_.get("end_ms"), (int, float)) and -PRE_SNAPSHOT_MS - 0.001 <= ps_["start_ms"] <= ps_["end_ms"] < 0
    unbacked = [p.get("slot") for p in pulses if p.get("verified_with_d") and not (
        (p.get("pre_provenance") or {}).get("ok") and (p.get("provenance_after") or {}).get("ok") and pre_ok(p))]
    if unbacked:
        block.append(f"pulses {unbacked[:5]} verified with D without complete provenance before and after")
    missing = [p.get("slot") for p in pulses if "pre_provenance" not in p or "provenance_after" not in p]
    if missing:
        block.append(f"provenance records missing for pulses {missing[:5]}")
    detail["incomplete_provenance_scans"] = sum(
        1 for p in pulses for k in ("pre_provenance", "provenance_after") if not (p.get(k) or {}).get("ok", True))
    comms = {}
    for p in pulses:
        for t in p.get("verified_with_d") or []:
            c = (p.get("lag_comm") or {}).get(str(t), "?")
            comms[c] = comms.get(c, 0) + 1
    detail.update(rule=ctl["stop_rule"], pulses=len(pulses),
                  with_d=sum(1 for p in pulses if p.get("verified_with_d")), d_comms=comms,
                  pre_snapshot_unavailable=sum(1 for p in pulses if not (p.get("pre_snapshot") or {}).get("ok")),
                  name_errors=sum(1 for p in pulses if p.get("lag_name_error")))
    return stop, block, detail


# plan 46: the navigation-state guard g2 (nav_guard2.py) Experiment 8 attempt 3 runs under, pinned by its SHA-256. Attempts
# without a nav_guard record are rq4-live-1 attempts (exp8b), verifiable at attempt level but never pooled with g2 ones.
NAV_GUARD_FILE = Path(__file__).with_name("nav_guard2.py")
NAV_GUARD2 = {"version": "g2", "sha256": "428a5588e47613ed5d0575d6a6357ad7718867904e609142b303dacc83ea6a13"}
CURRENT_NAV_GUARD = {"mx4-1": NAV_GUARD2, "mx5-1": NAV_GUARD2}  # mx5-1: plan 48


def nav_guard_ref(root):
    """Plan 46: the nav guard named by every attempt of a stage root (None = rq4-live-1), one and the same."""
    refs = {json.dumps(json.loads(p.read_text()).get("nav_guard"), sort_keys=True)
            for p in sorted(Path(root).glob("*-a*/stage_summary.json"))}
    if len(refs) > 1:
        raise ValueError(f"{root} mixes nav guard versions: {sorted(refs)}")
    return json.loads(refs.pop()) if refs else "empty"


# plan 48.18: the virtual-plant ground floor f2 (plant_floor2.py) Experiment 9 runs under from try 4, pinned by its SHA-256
PLANT_FLOOR_FILE = Path(__file__).with_name("plant_floor2.py")
PLANT_FLOOR2 = {"version": "f2", "sha256": "f23a4bfc71579b2921b130c7bce2aeffcfd23e8bab0abdfda4263d61e305f3bf"}
CURRENT_PLANT_FLOOR = {"mx5-1": PLANT_FLOOR2}


def plant_floor_ref(root):
    """Plan 48.18: the plant floor named by every attempt of a stage root (None = the TASK-027 plant), one and the same."""
    refs = {json.dumps(json.loads(p.read_text()).get("plant_floor"), sort_keys=True)
            for p in sorted(Path(root).glob("*-a*/stage_summary.json"))}
    if len(refs) > 1:
        raise ValueError(f"{root} mixes plant floor versions: {sorted(refs)}")
    return json.loads(refs.pop()) if refs else "empty"


def controller_ref(root):
    """Plan 42: the controller amendment named by every attempt (and the M0 bench) of a stage root, which must be one and
    the same (None = the plan-38 controller); a root mixing them is refused."""
    refs = set()
    for p in sorted(Path(root).glob("*-a*/stage_summary.json")):
        c = json.loads(p.read_text()).get("controller")
        refs.add(json.dumps(c, sort_keys=True))
    bench = Path(root) / "train_bench.json"
    if bench.is_file():
        refs.add(json.dumps(json.loads(bench.read_text()).get("controller"), sort_keys=True))
    if len(refs) > 1:
        raise ValueError(f"{root} mixes controller versions: {sorted(refs)}")
    return json.loads(refs.pop()) if refs else "empty"


def train_findings(ps, condition, summary, run_mode, entry):
    """(stop, block, detail) for one attempt."""
    stop, block, detail = [], [], {}
    if not isinstance(ps, dict):
        return stop, block, detail
    if condition not in PAUSE_LENGTH_MS:
        if ps.get("train_sha256") is not None:
            stop.append(f"a train SHA-256 is recorded for the non-pause condition {condition}")
        return stop, block, detail
    rec = ps.get("pause") or {}
    if ps.get("train_sha256") != entry["sha256"] or rec.get("train_sha256") != entry["sha256"]:
        stop.append("the Pi executed a train other than the slot's frozen train")
        return stop, block, detail
    if run_mode == "dry-run":
        return stop, block, detail
    train, pulses = entry["train"], rec.get("pulses") or []
    L = PAUSE_LENGTH_MS[condition]
    t0, deadline = rec.get("t0"), rec.get("deadline")
    offs = [e for e in ps.get("pulse_protocol") or [] if e.get("cmd") == "PULSE_OFF"]
    t_off = offs[0]["t_mono"] if offs else float("inf")
    if not isinstance(t0, (int, float)) or not isinstance(deadline, (int, float)):
        block.append("train start (t0) or deadline not recorded")
        return stop, block, detail
    k = len(pulses)
    if [p.get("slot") for p in pulses] != list(range(k)) or k > len(train):
        block.append("executed pulses are not the frozen train's prefix")
        return stop, block, detail
    late, lengths = [], []
    for i, p in enumerate(pulses):
        s_ms, l_ms = train[i]
        due = t0 + s_ms / 1000.0
        if p.get("scheduled_ms") != s_ms or p.get("length_ms") != l_ms or l_ms != L:
            block.append(f"pulse {i} differs from the frozen train")
            continue
        if due + l_ms / 1000.0 + MARGIN_S > deadline + 1e-9 or due >= t_off:
            block.append(f"pulse {i} executed although the deadline rule or PULSE_OFF excluded it")
        lt = (p["t_stop_send"] - due) * 1000.0
        late.append(lt)
        if not 0.0 <= lt <= LATE_MAX_MS:
            block.append(f"pulse {i} started {lt:.2f} ms after its scheduled time (allowed 0-{LATE_MAX_MS:g})")
        c = p["commanded_s"] * 1000.0
        lengths.append(c)
        cut = p.get("interrupted_by_disable") and i == k - 1
        if not cut and not L <= c <= L + LONG_MAX_MS:
            block.append(f"pulse {i} commanded {c:.2f} ms (allowed {L}-{L + LONG_MAX_MS:g})")
        if p.get("interrupted_by_disable") and i != k - 1:
            block.append(f"pulse {i} was cut by PULSE_OFF but is not the last pulse")
    if k < len(train):
        s_ms, l_ms = train[k]
        due = t0 + s_ms / 1000.0
        if due + l_ms / 1000.0 + MARGIN_S <= deadline - BAND_S and due < t_off - BAND_S:
            block.append(f"pulse {k} was eligible (deadline rule and PULSE_OFF) but did not execute")
    per = PER_WINDOW[condition]
    full = [i for i, p in enumerate(pulses) if not p.get("interrupted_by_disable")]
    E = 0
    while (E + 1) * per <= len(full) and full[(E + 1) * per - 1] == (E + 1) * per - 1:
        E += 1
    total_ms = sum(pulses[i]["commanded_s"] * 1000.0 for i in range(E * per))
    total_all_t = sum(pulses[i]["commanded_s"] * 1000.0 for i in range(E * per) if not pulses[i].get("verified_with_d"))
    nominal = NOMINAL_MS_PER_WINDOW[condition]
    rate = total_ms / E if E else None
    if not E:
        block.append("no complete window of the train executed")
    elif not abs(rate - nominal) <= RATE_TOL * nominal:
        block.append(f"commanded stopped time {rate:.2f} ms/s is outside {nominal} ms/s +/- {RATE_TOL:.1%}")
    detail.update(train_sha256=entry["sha256"], executed_pulses=k, complete_windows=E, stopped_ms_per_window=rate,
                  stopped_ms_per_window_all_T=(total_all_t / E if E else None),  # plan 42 sensitivity (D pulses as 0)
                  nominal_ms_per_window=nominal, lateness_ms_max=max(late) if late else None,
                  commanded_ms_min=min(lengths) if lengths else None, commanded_ms_max=max(lengths) if lengths else None,
                  observer_stop_ms_max=max(((p["stop_verified"] - p["t_stop_send"]) * 1000.0 for p in pulses
                                            if p.get("stop_verified") is not None), default=None),
                  phase_residues=trains3.phase_residues([(p["t_stop_send"] - t0) * 1000.0 for p in pulses]))
    return stop, block, detail


def block_ratio_findings(rows, by_slot):
    """Per block with accepted P80 and P20X4: the stopped-time ratio must lie within 0.95-1.05 (plan 14.4; a failing
    block is a campaign STOP). Returns (stop_reasons, {block: ratio})."""
    acc = {}
    for row in rows:
        if row["condition"] not in ("P80", "P20X4"):
            continue
        a = [r for _, r in by_slot.get(row["slot"], []) if r["status"] == "ACCEPTED"]
        if a:
            acc[(row["block"], row["condition"])] = a[0]["detail"]["train"]["stopped_ms_per_window"]
    stop, ratios = [], {}
    for b in sorted({b for b, _ in acc}):
        if (b, "P80") in acc and (b, "P20X4") in acc:
            r = acc[(b, "P80")] / acc[(b, "P20X4")]
            ratios[b] = r
            if not BLOCK_RATIO[0] <= r <= BLOCK_RATIO[1]:
                stop.append(f"block {b}: P80/P20X4 commanded stopped-time ratio {r:.4f} outside {BLOCK_RATIO}")
    return stop, ratios
