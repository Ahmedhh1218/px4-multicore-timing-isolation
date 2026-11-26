"""Host-only positive/negative control for the L3 fail-stop classifier on REAL PX4 (TASK-035 A2). Never touches the Pi.

The L3 soak on the Pi is Disarmed, so it cannot produce the arm-edge HRT stall; this control shows, on real PX4 SITL
builds of the exact W1 and W1H sources, that `l3_probe` + `l3_soak.classify` name each failure correctly (the
MULTI_WQ_STALL class names the A1 stall's observable signature; here its cause is known, since only W1 carries the race):

  positive (W1, the unpatched source): cycle arm/disarm edges (sitl_soak) until the real HRT stall, then take the L3
           suspect probe and, CONFIRM_GAP_S later, the confirmation probe -> MULTI_WQ_STALL must be among its findings
           (BOTH canaries, cpuload and vehicle_land_detected, stale; the top class is ARMED: the stall follows an arm
           edge).
  negative (W1H, the fixed source): with PX4 healthy, `simulator_sih stop` removes the simulated sensor source while the HRT stays
           live -> after the same confirmation the class must be SENSOR_PATH_LOSS (plant_silent), never MULTI_WQ_STALL.

    python3 -m common_pil.hrt_harness.l3_classifier_control --w1 BUILD_W1 --w1h BUILD_W1H --out control.json \
        --w1-sha SHA --w1h-sha SHA      # required: refuse unless the two ELFs are exactly these

The report embeds both builds' paths and ELF hashes, the patch-0012 markers found in each ELF (the W1 build must
carry the old HRT code and not the fix, the W1H build the reverse), the arguments and the classifier version. Exit
status 0 only if every verdict holds; 2 if an ELF is not the expected one; 1 otherwise.
"""
import argparse
import hashlib
import json
import sys
import tempfile
import time
from pathlib import Path

from common_pil import l3_probe, l3_soak, pi_elf_check
from common_pil.hrt_harness import sitl_soak

NO_PLANT = {"heartbeat_age_s": 0.5, "heartbeat_armed": False, "hil_sent_recent": False, "host_error": None}
PLANT = dict(NO_PLANT, hil_sent_recent=True)


def _confirmed(client, host):
    suspect = l3_probe.probe(client)
    time.sleep(l3_soak.CONFIRM_GAP_S)
    confirm = l3_probe.probe(client)
    cls, detail = l3_soak.classify(confirm, suspect if suspect.get("commander_cycles") is not None else None, host)
    return {"suspect": suspect, "confirm": confirm, "suspicious": l3_soak.suspicious(suspect, host),
            "class": cls, "detail": detail}


def positive(build, instance, cpus, co_cpus, max_edges, tries):
    runs = []
    for k in range(tries):
        with tempfile.TemporaryDirectory(prefix="l3ctl_w1_") as work:
            co = sitl_soak.CoRunner(co_cpus, work) if co_cpus else None
            s = sitl_soak.Soak(build, instance + k, cpus, work)
            client = l3_probe.px4_client(build, instance + k)
            run = {"try": k + 1, "stalled_at_edge": None}
            try:
                if co:
                    co.start()
                run["trigger_modules_running"] = s.start()
                armed = False
                for n in range(max_edges):
                    s.client("commander", "disarm" if armed else "arm", "-f")
                    armed = not armed
                    time.sleep(0.6)
                    if not s.liveness()["ok"]:
                        run["stalled_at_edge"] = n + 1
                        run["l3"] = _confirmed(client, PLANT)   # the plant (SIH) is "sending": attribution irrelevant
                        break
            finally:
                s.stop()
                if co:
                    co.stop()
            runs.append(run)
            if run["stalled_at_edge"]:
                break
    return runs


def negative(build, instance, cpus):
    with tempfile.TemporaryDirectory(prefix="l3ctl_w1h_") as work:
        s = sitl_soak.Soak(build, instance, cpus, work)
        client = l3_probe.px4_client(build, instance)
        try:
            s.start()
            healthy = _confirmed(client, PLANT)
            s.client("simulator_sih", "stop")
            time.sleep(2.0)
            lost = _confirmed(client, NO_PLANT)
        finally:
            s.stop()
    return {"healthy": healthy, "sensor_source_stopped": lost}


def identity(build):
    """ELF hash and which HRT code it carries (the pi_elf_check markers of patch 0012, read from the ELF's bytes)."""
    data = (Path(build) / "bin" / "px4").read_bytes()
    return {"build": str(Path(build).resolve()), "elf_sha256": hashlib.sha256(data).hexdigest(),
            "hrt_fix_marker_present": pi_elf_check.HRT_FIX_MARKER in data,
            "hrt_old_marker_present": pi_elf_check.HRT_OLD_MARKER in data}


def identity_problems(ids, w1_sha, w1h_sha):
    p = []
    for name, want in (("w1", w1_sha), ("w1h", w1h_sha)):
        if not want or ids[name]["elf_sha256"] != want:
            p.append(f"{name} ELF is {ids[name]['elf_sha256']}, not {want}")
    if not (ids["w1"]["hrt_old_marker_present"] and not ids["w1"]["hrt_fix_marker_present"]):
        p.append("the W1 build does not carry the original (unpatched) HRT code")
    if not (ids["w1h"]["hrt_fix_marker_present"] and not ids["w1h"]["hrt_old_marker_present"]):
        p.append("the W1H build does not carry patch 0012")
    return p


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--w1", required=True)
    ap.add_argument("--w1h", required=True)
    ap.add_argument("--cpus", default="5,6")
    ap.add_argument("--co-cpus", default="7")
    ap.add_argument("--max-edges", type=int, default=300)
    ap.add_argument("--tries", type=int, default=3)
    ap.add_argument("--out", required=True)
    ap.add_argument("--w1-sha", required=True, help="refuse unless the W1 ELF has this SHA-256")
    ap.add_argument("--w1h-sha", required=True, help="refuse unless the W1H ELF has this SHA-256")
    a = ap.parse_args(argv)
    ids = {"w1": identity(a.w1), "w1h": identity(a.w1h)}
    bad = identity_problems(ids, a.w1_sha, a.w1h_sha)
    if bad:
        print(json.dumps({"refused": bad, "identity": ids}))
        return 2
    rep = {"l3_version": l3_soak.L3_VERSION, "args": vars(a), "identity": ids,
           "positive_w1": positive(a.w1, 71, a.cpus, a.co_cpus, a.max_edges, a.tries),
           "negative_w1h": negative(a.w1h, 81, a.cpus)}
    pos = [r for r in rep["positive_w1"] if r.get("l3")]
    rep["verdict"] = {
        "positive_stall_seen": bool(pos),
        # the positive stall happens right after a deliberate arm edge, so ARMED is its (correct) top class; the HRT
        # diagnosis must still be among its findings, independent of the arm state
        "positive_multi_wq_stall_finding": bool(pos) and "MULTI_WQ_STALL" in pos[-1]["l3"]["detail"].get("findings", []),
        "positive_not_single_wq_only": bool(pos) and "SINGLE_WQ_STALL" not in pos[-1]["l3"]["detail"].get("findings", []),
        "negative_healthy_ok": rep["negative_w1h"]["healthy"]["class"] == "OK",
        "negative_classified_sensor_loss": rep["negative_w1h"]["sensor_source_stopped"]["class"] == "SENSOR_PATH_LOSS",
        "negative_no_multi_wq_finding": "MULTI_WQ_STALL" not in rep["negative_w1h"]["sensor_source_stopped"]["detail"].get(
            "findings", []),
    }
    rep["passed"] = all(rep["verdict"].values())
    Path(a.out).write_text(json.dumps(rep, indent=1, default=str))
    print(json.dumps({"passed": rep["passed"], **rep["verdict"]}))
    return 0 if rep["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
