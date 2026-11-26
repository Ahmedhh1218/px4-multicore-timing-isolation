"""Pi-side lifecycle for the TASK-035 armed virtual-plant stages (protocol section 6.4). Runs ON the Pi.

Exclusively owns one PX4 process (the pinned build named by ``--profile`` in ``pi_build_profiles.json``, started
exactly as ``pi_runtime`` does: fresh owned run directory under ~/px4-build/task028-runs, binary SHA-256 checked against
that profile, owned storage, per-run parameter wrapper).
It never arms anything itself; the host drives the scenario through ``armed_live`` over UDP.

Line protocol (stdout lines out, stdin lines in):

  -> STARTED                        PX4 is booting
  -> EVIDENCE {json}                raw answers for armed_preflight.collect_pi, collected with NO MAVLink instance
  <- MAVLINK                        start the MAVLink instance (14561 -> host 14560) with the scenario's streams
  -> MAVLINK_READY {json}
  <- STOP                           end the stage
  -> RESULT {json}                  after teardown

Safety behaviour:
- **Dry-run mode:** ``commander status`` is polled every ``poll_s``. Anything other than Disarmed tears PX4 down at
  once, because the dry run must never arm.
- **Armed mode:** the vehicle state is only recorded; the host scenario drives arming and disarming. At STOP (or on
  any error, deadline or lost control channel) the runner confirms Disarmed. If PX4 is not confirmed Disarmed, it sends
  a normal ``commander disarm``, then ``commander disarm -f``, and records both. Actuators are virtual
  (``pwm_out_sim``), so a forced disarm of the software vehicle has no physical effect.
- **Final state (amendment A2):** ``final_disarmed`` is true only if the *published* ``vehicle_status`` and
  ``actuator_armed`` are both fresh and disarmed, the commander loop advanced between two reads, and the commander's
  own line says Disarmed with no failsafe. Stale published state or a stalled commander is ``unknown``, never safe
  (the A1 M1 stop: the commander's in-memory line said Disarmed while its loop had stopped and the last published
  state was ARMED). Every state sample also records whether the commander loop advanced since the previous one; a
  sample from a stalled loop has an unknown arm state.
- **Abort-time diagnostics (amendment A2):** when a stage ends with an error, an unconfirmed final state or a stalled
  commander, per-thread CPU/state/wchan of the PX4 process (two ``/proc`` samples), ``top -H`` and PX4's
  ``work_queue status`` and ``perf`` are captured, bounded, before teardown. They are observability only and change
  no gate.
- A hard alarm bounds the whole stage. SIGTERM/SIGHUP (for example a dropped ssh session) tear down the same way.

    python3 -m common_pil.pi_armed_runtime --mode dry-run|armed --profile W1H --build DIR --run DIR --peer 192.168.50.1 \
        --params-json '{"SYS_HITL": 1, ...}' --evidence-params THR_MDL_FAC,...
"""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

from common_pil import pi_runtime

MODES = ("dry-run", "armed")
TARGET_PORT, HOST_PORT = 14561, 14560
REQUESTED_STREAMS = {"ATTITUDE": 25.0, "LOCAL_POSITION_NED": 25.0, "POSITION_TARGET_LOCAL_NED": 10.0,
                     "EXTENDED_SYS_STATE": 2.0, "ESTIMATOR_STATUS": 1.0, "SYS_STATUS": 1.0}
ZEROED_STREAMS = ("COMMAND_LONG", "HIL_STATE_QUATERNION")
SNAPSHOT = (("commander", "status"), ("commander", "check"), ("ekf2", "status"),
            ("listener", "failsafe_flags", "-n", "1"), ("listener", "vehicle_status", "-n", "1"))
MAX_STAGE_S = 900
# Amendment A2: the only Pi build TASK-035 may run (must equal armed_preflight.PI_PROFILE; a test ties them). The
# runner refuses every other profile itself, so a direct invocation cannot start the A1 W1 binary.
TASK035_PROFILE = "W1H"
# A2 ladder L3 ONLY: the L2-verified W1H ELF (= armed_preflight.L3_W1H_ELF_SHA256; a test ties them). Before the L4
# freeze the W1H registry pin is a fail-closed placeholder; this lets the Disarmed dry-run soak start exactly that ELF
# and nothing else. Refused in armed mode.
L3_W1H_ELF_SHA256 = "5ee0e11a4df267aa6d87709e99f63fbaaed2089afdc664ca9b67577af5f0fcf1"


def emit(tag, obj=None):
    print(tag if obj is None else f"{tag} {json.dumps(obj, sort_keys=True)}", flush=True)


_ARM_LINE = re.compile(r"\[commander\]\s+(Armed|Disarmed)\s*$", re.M)
_NAV_LINE = re.compile(r"\[commander\]\s+navigation mode:\s*(.+?)\s*$", re.M)
_USER_NAV_LINE = re.compile(r"\[commander\]\s+user intended navigation mode:\s*(.+?)\s*$", re.M)
_CHECK_LINE = re.compile(r"\[commander\]\s+Preflight check:\s*(OK|FAILED)\s*$", re.M)
_CYCLE_LINE = re.compile(r"^commander:\s*cycle:\s*(\d+)\s+events", re.M)
_LISTENER_TS = re.compile(r"^\s*timestamp:\s*\d+\s*\(([0-9.]+) seconds ago\)", re.M)
# The commander publishes vehicle_status and actuator_armed at >= 2 Hz (Commander.cpp:1931-1945, d6f12ad).
FRESH_S = 1.0
LIVENESS_GAP_S = 0.5
DIAG_COMMANDS = (("work_queue", "status"), ("perf",))


def arm_state(status_text):
    """True if the exact `commander status` line says Disarmed, False if Armed, None if absent (unknown)."""
    m = _ARM_LINE.search(status_text or "")
    return None if m is None else m.group(1) == "Disarmed"


def is_disarmed(status_text):
    return arm_state(status_text) is True


def commander_cycles(status_text):
    """The commander loop's perf count from `commander status`, or None."""
    m = _CYCLE_LINE.search(status_text or "")
    return int(m.group(1)) if m else None


def listener_sample(text, field):
    """(age_s, value) of one `listener <topic> -n 1` print: age from its '(x seconds ago)', value of `field`."""
    age = _LISTENER_TS.search(text or "")
    val = re.search(rf"^\s*{re.escape(field)}:\s*(\S+)\s*$", text or "", re.M)
    return (float(age.group(1)) if age else None), (val.group(1) if val else None)


def classify_final(status_before, status_after, vehicle_status_text, actuator_armed_text):
    """Final vehicle state from four reads taken in this order: `commander status`, `listener vehicle_status`,
    `listener actuator_armed`, `commander status` (at least LIVENESS_GAP_S later).

    'disarmed' needs ALL of: published vehicle_status fresh with arming_state 1; actuator_armed (what output modules
    obey) fresh with armed False; the commander loop count strictly increased between the two status reads (a
    decrease is a perf_reset_all, e.g. at log start, and proves nothing; the caller re-reads); the commander's own
    line Disarmed and not in failsafe (a live commander never reports failsafe while Disarmed). 'armed' when any fresh
    published source, or the commander's line, says armed. Anything else is 'unknown'. Never safe from the in-memory
    line alone."""
    before, after = commander_cycles(status_before), commander_cycles(status_after)
    vs_age, vs_state = listener_sample(vehicle_status_text, "arming_state")
    aa_age, aa_armed = listener_sample(actuator_armed_text, "armed")
    line = arm_state(status_after)
    facts = {"commander_line": {True: "Disarmed", False: "Armed", None: None}[line],
             "commander_in_failsafe": "in failsafe: no" not in (status_after or ""),
             "commander_cycles": [before, after],
             "commander_alive": before is not None and after is not None and after > before,
             "vehicle_status_age_s": vs_age, "vehicle_status_arming_state": vs_state,
             "actuator_armed_age_s": aa_age, "actuator_armed": aa_armed, "fresh_limit_s": FRESH_S}
    vs_fresh = vs_age is not None and vs_age < FRESH_S
    aa_fresh = aa_age is not None and aa_age < FRESH_S
    if (vs_fresh and vs_state == "2") or (aa_fresh and aa_armed == "True") or line is False:
        facts["class"] = "armed"
    elif (vs_fresh and vs_state == "1" and aa_fresh and aa_armed == "False" and facts["commander_alive"]
          and line is True and not facts["commander_in_failsafe"]):
        facts["class"] = "disarmed"
    else:
        facts["class"] = "unknown"
    return facts


def _read(path, limit=256):
    try:
        return path.read_text(errors="replace")[:limit].strip()
    except OSError as e:
        return f"<{type(e).__name__}>"


def _thread_rows(pid, proc):
    rows, errors = {}, []
    try:
        tasks = sorted((proc / str(pid) / "task").iterdir(), key=lambda p: int(p.name))
    except OSError as e:
        return rows, [f"task list: {type(e).__name__}: {e}"]
    for t in tasks:
        try:
            stat = (t / "stat").read_text()
            comm = stat[stat.index("(") + 1:stat.rindex(")")]
            f = stat[stat.rindex(")") + 2:].split()   # f[0] is field 3 (state) of proc(5)
            status = {k: v.strip() for k, _, v in (ln.partition(":") for ln in (t / "status").read_text().splitlines())}
            rows[t.name] = {"comm": comm, "state": f[0], "ticks": int(f[11]) + int(f[12]), "priority": int(f[15]),
                            "nice": int(f[16]), "processor": int(f[36]), "policy": int(f[38]),
                            "wchan": _read(t / "wchan"), "cpus_allowed": status.get("Cpus_allowed_list"),
                            "ctxt_voluntary": status.get("voluntary_ctxt_switches"),
                            "ctxt_nonvoluntary": status.get("nonvoluntary_ctxt_switches")}
        except (OSError, ValueError, IndexError) as e:   # a thread may exit between listing and reading
            errors.append(f"{t.name}: {type(e).__name__}: {e}")
    return rows, errors


def thread_diagnostics(pid, command=None, gap_s=0.5, proc=Path("/proc"), top_timeout_s=5):
    """Per-thread picture of a (possibly stalled) PX4 process. Observability only: never raises, bounded in time."""
    out = {"pid": pid, "gap_s": gap_s, "errors": []}
    try:
        hz = os.sysconf("SC_CLK_TCK")
        a, ea = _thread_rows(pid, proc)
        t0 = time.monotonic()
        time.sleep(gap_s)
        b, eb = _thread_rows(pid, proc)
        dt = max(time.monotonic() - t0, 1e-6)
        out["errors"] += ea + eb
        threads = []
        for tid, row in b.items():
            row = dict(row, tid=int(tid))
            row["cpu_fraction"] = round((row["ticks"] - a[tid]["ticks"]) / hz / dt, 3) if tid in a else None
            threads.append(row)
        out["threads"] = sorted(threads, key=lambda r: -(r["cpu_fraction"] or 0.0))
    except Exception as e:  # noqa: BLE001
        out["errors"].append(f"proc sampling: {type(e).__name__}: {e}")
    try:
        top = subprocess.run(["top", "-H", "-b", "-n", "1", "-p", str(pid)], capture_output=True, text=True,
                             timeout=top_timeout_s)
        out["top_H"] = top.stdout[-20000:]
    except Exception as e:  # noqa: BLE001
        out["errors"].append(f"top: {type(e).__name__}: {e}")
    if command is not None:
        out["px4"] = {}
        for cmd in DIAG_COMMANDS:
            try:
                out["px4"][" ".join(cmd)] = command(*cmd)[1][-20000:]
            except Exception as e:  # noqa: BLE001
                out["px4"][" ".join(cmd)] = f"<{type(e).__name__}: {e}>"
    return out


def _first(regex, text):
    m = regex.search(text or "")
    return m.group(1) if m else None


class Aborted(RuntimeError):
    pass


def execute(mode, build, run, peer, params, evidence_params, poll_s=2.0, snapshot_every_s=10.0,
            stdin_fd=0, max_stage_s=MAX_STAGE_S, running_poll_s=0.5, silence_s=10.0, armed_poll_s=1.5, profile=None,
            l3_dry_run_elf=None):
    if mode not in MODES:
        raise ValueError("unknown mode")
    if profile != TASK035_PROFILE:
        raise ValueError(f"TASK-035 runs only the {TASK035_PROFILE} build profile, not {profile!r}")
    binary_sha = pi_runtime.profile_config(profile)["binary_sha256"]
    if l3_dry_run_elf is not None:
        if mode != "dry-run" or l3_dry_run_elf != L3_W1H_ELF_SHA256:
            raise ValueError("the L3 ELF override is only the L2-verified W1H ELF, and only in dry-run mode")
        binary_sha = l3_dry_run_elf
    if subprocess.run(["pgrep", "-x", "px4"], capture_output=True).returncode != 1:
        raise ValueError("existing PX4 process or failed process check")
    binary, wrapper = pi_runtime.prepare(build, run, binary_sha, params)
    records, states, snapshots = [], [], []
    result = {"kind": "task035_pi_stage", "mode": mode, "build_profile": profile, "binary_sha256": binary_sha,
              "l3_dry_run_elf": l3_dry_run_elf is not None,
              "params_applied": params, "arming_commanded_by_this_process": False,
              "ready": False, "clean_exit": False, "states": states, "snapshots": snapshots}

    def command(module, *args, allow_nonzero=True, timeout=4):
        offset = (run / "px4.log").stat().st_size
        completed = subprocess.run([str(binary.parent / ("px4-" + module)), "--instance", str(pi_runtime.INSTANCE),
                                    *args], capture_output=True, text=True, timeout=timeout)
        output = pi_runtime.command_output(completed.stdout, run / "px4.log", offset)
        records.append({"module": module, "args": list(args), "returncode": completed.returncode,
                        "combined_output": output, "t_unix": time.time()})
        (run / "commands.json").write_text(json.dumps(records, indent=1))
        if completed.returncode and not allow_nonzero:
            raise RuntimeError(f"{module} {' '.join(args)} failed")
        return completed.returncode, output

    def record_state(tag, with_check=False):
        _, text = command("commander", "status")
        disarmed = arm_state(text)
        # Liveness (A2): the commander loop count must move between samples. A frozen count means the line below is
        # the commander's in-memory state, not what it publishes, so the arm state is unknown.
        # A decrease is a perf_reset_all (the logger resets every counter when it starts a log, e.g. on arming): the
        # sample is not judged and the next one must show a strict increase over it.
        cycles = commander_cycles(text)
        prev = states[-1].get("commander_cycles") if states else None
        alive = False if cycles is None else (None if prev is None or cycles < prev else cycles > prev)
        # "in failsafe" is always "no" while a LIVE commander is Disarmed (failsafe/framework.cpp:452-455).
        state = {"t_unix": time.time(), "tag": tag, "disarmed": disarmed is True,
                 "arm_state_known": disarmed is not None and alive is not False,
                 "commander_cycles": cycles, "commander_alive": alive,
                 "failsafe_no": "in failsafe: no" in text, "nav_mode": _first(_NAV_LINE, text),
                 "user_nav_mode": _first(_USER_NAV_LINE, text)}
        if with_check:  # PX4's own canArm() for the actual navigation state (Commander.cpp:296-302, 1868-1880)
            _, check = command("commander", "check")
            state["preflight_check"] = _first(_CHECK_LINE, check)
        states.append(state)
        if disarmed is not True and mode == "dry-run":
            raise Aborted(f"dry-run: PX4 did not report Disarmed ({'armed' if disarmed is False else 'unknown'})")
        if alive is False and mode == "dry-run":
            raise Aborted("dry-run: the commander loop did not advance between two samples")
        return disarmed is False

    def snapshot(tag):
        snapshots.append({"tag": tag, "t_unix": time.time(),
                          "outputs": {" ".join(c): command(*c)[1] for c in SNAPSHOT}})

    stop_signals = (signal.SIGTERM, signal.SIGHUP, signal.SIGALRM, signal.SIGINT)

    def interrupted(signum, frame):
        for sig in stop_signals:  # a second signal must not interrupt the teardown that follows
            signal.signal(sig, signal.SIG_IGN)
        raise Aborted(f"signal {signum}")

    for sig in stop_signals:
        signal.signal(sig, interrupted)
    process = None
    stdin = os.fdopen(stdin_fd, "rb", buffering=0, closefd=False)

    last_heard = [time.monotonic()]

    def read_line(timeout):
        """Next control line other than ALIVE, or None. The host sends ALIVE every <= 2 s once EVIDENCE is out;
        silence longer than ``silence_s`` (a half-open ssh link, a dead host) aborts the stage."""
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if select.select([stdin], [], [], max(0.0, left))[0]:
                line = stdin.readline()
                if not line:
                    raise Aborted("control channel closed")
                last_heard[0] = time.monotonic()
                text = line.strip().decode(errors="replace")
                if text != "ALIVE":
                    return text
            if time.monotonic() - last_heard[0] > silence_s:
                raise Aborted(f"no word from the host for more than {silence_s:.0f} s")
            if time.monotonic() >= end:
                return None

    with (run / "px4.log").open("x") as log:
        try:
            signal.alarm(max_stage_s)
            process = subprocess.Popen(["stdbuf", "-oL", "-eL", str(binary), "-d", "-i", str(pi_runtime.INSTANCE),
                                        "-w", str(run), "-s", str(wrapper), str(run)], stdout=log, stderr=log,
                                       start_new_session=True)
            emit("STARTED")
            deadline = time.monotonic() + 15
            while not (run / "startup_complete").is_file():
                if process.poll() is not None:
                    raise RuntimeError("PX4 exited during startup")
                if time.monotonic() > deadline:
                    raise RuntimeError("startup deadline exceeded")
                time.sleep(0.1)
            deadline = time.monotonic() + 5
            while not pi_runtime.logger_ready(command("logger", "status")[1], run / "storage/log"):
                if time.monotonic() > deadline:
                    raise RuntimeError("logger did not establish owned storage")
                time.sleep(0.1)
            record_state("booted")
            # Raw answers for armed_preflight.collect_pi, before any MAVLink instance exists.
            answers = {}
            for cmd in (("ver", "all"), ("pwm_out_sim", "status"), ("commander", "status"), ("mavlink", "status"),
                        *(("param", "show", p) for p in evidence_params), ("camera_trigger", "status")):
                answers[" ".join(cmd)] = command(*cmd)
            evidence = {"answers": answers, "alias_file": (build / "bin/px4-alias.sh").read_text(),
                        "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
                        "collected_at_utc": _utc_now()}
            (run / "evidence_raw.json").write_text(json.dumps(evidence, indent=1))
            emit("EVIDENCE", evidence)
            last_heard[0] = time.monotonic()
            while True:
                line = read_line(poll_s)
                if process.poll() is not None:
                    raise RuntimeError("PX4 exited unexpectedly")
                record_state("pre_mavlink")
                if line is None:
                    continue
                if line == "STOP":
                    raise Aborted("stopped by host before MAVLink start")
                if line != "MAVLINK":
                    raise Aborted(f"unexpected control line {line!r}")
                break
            command("mavlink", "start", "-u", str(TARGET_PORT), "-o", str(HOST_PORT), "-t", peer, "-m", "custom",
                    "-r", "1000000", allow_nonzero=False)
            deadline = time.monotonic() + 15
            while f"UDP ({TARGET_PORT}" not in command("mavlink", "status")[1]:
                if time.monotonic() > deadline:
                    raise RuntimeError("MAVLink not ready")
                time.sleep(0.2)
            for name in ZEROED_STREAMS:
                command("mavlink", "stream", "-u", str(TARGET_PORT), "-s", name, "-r", "0", allow_nonzero=False)
            for name, rate in REQUESTED_STREAMS.items():
                command("mavlink", "stream", "-u", str(TARGET_PORT), "-s", name, "-r", str(rate), allow_nonzero=False)
            _, streams = command("mavlink", "status", "streams")
            missing = [s for s in REQUESTED_STREAMS if s not in streams]
            if missing:
                raise RuntimeError(f"requested streams not active: {missing}")
            result["ready"] = True
            emit("MAVLINK_READY", {"streams_raw": streams})
            last_snapshot = time.monotonic()
            while True:
                # armed mode: no `commander check` (it forces a health re-report) and a slower status poll, so the
                # monitor perturbs the control-quality measurement as little as possible
                line = read_line(running_poll_s if mode == "dry-run" else armed_poll_s)
                if process.poll() is not None:
                    raise RuntimeError("PX4 exited unexpectedly")
                record_state("running", with_check=(mode == "dry-run"))
                if time.monotonic() - last_snapshot >= snapshot_every_s:
                    snapshot("periodic")
                    last_snapshot = time.monotonic()
                if line is None:
                    continue
                if line == "STOP":
                    break
                raise Aborted(f"unexpected control line {line!r}")
        except BaseException as error:  # noqa: BLE001 -- every path must tear down the owned process
            result["error"] = f"{type(error).__name__}: {error}"
        finally:
            signal.pthread_sigmask(signal.SIG_BLOCK, stop_signals)  # nothing may interrupt the teardown
            for sig in stop_signals:
                signal.signal(sig, signal.SIG_IGN)
            signal.alarm(0)
            if process is not None and process.poll() is None:
                def final_state():
                    before = command("commander", "status")[1]
                    vs = command("listener", "vehicle_status", "-n", "1")[1]
                    aa = command("listener", "actuator_armed", "-n", "1")[1]
                    time.sleep(LIVENESS_GAP_S)
                    after = command("commander", "status")[1]
                    b, a = commander_cycles(before), commander_cycles(after)
                    if b is not None and a is not None and a < b:   # perf reset between the reads: prove it again,
                        before = after                              # with fresh published samples as well
                        vs = command("listener", "vehicle_status", "-n", "1")[1]
                        aa = command("listener", "actuator_armed", "-n", "1")[1]
                        time.sleep(LIVENESS_GAP_S)
                        after = command("commander", "status")[1]
                    return classify_final(before, after, vs, aa), after

                try:
                    # Disarm first (a snapshot is up to 5 slow client calls); a normal disarm is refused while not
                    # landed (Commander.cpp:643-660), so escalate to -f (param2 21196, 948-972): virtual actuators only.
                    facts, final = final_state()
                    if facts["class"] != "disarmed":
                        result["disarm_attempts"] = [command("commander", "disarm")[1]]
                        time.sleep(1.0)
                        facts, final = final_state()
                        if facts["class"] != "disarmed":
                            result["disarm_attempts"].append(command("commander", "disarm", "-f")[1])
                            time.sleep(1.0)
                            facts, final = final_state()
                    result["final_state"] = facts
                    result["final_disarmed"] = facts["class"] == "disarmed"
                    result["final_no_failsafe"] = "in failsafe: no" in final
                except BaseException as error:  # noqa: BLE001
                    result["teardown_error"] = f"{type(error).__name__}: {error}"
                if "error" in result or not result.get("final_disarmed") or \
                        any(st.get("commander_alive") is False for st in states):
                    try:  # observability only: it must never delay or change the teardown below
                        diag = thread_diagnostics(process.pid, command)
                        (run / "thread_diagnostics.json").write_text(json.dumps(diag, indent=1))
                        result["abort_diagnostics"] = {
                            "file": "thread_diagnostics.json", "errors": diag.get("errors"),
                            "busiest": [{k: t.get(k) for k in ("tid", "comm", "state", "cpu_fraction", "wchan",
                                                               "processor")} for t in (diag.get("threads") or [])[:8]]}
                    except BaseException as error:  # noqa: BLE001
                        result["abort_diagnostics_error"] = f"{type(error).__name__}: {error}"
                if "teardown_error" not in result:
                    try:
                        try:
                            snapshot("final")
                            result["logger_status_final"] = command("logger", "status")[1]
                        except BaseException as error:  # noqa: BLE001 -- observability only; teardown continues
                            result["final_snapshot_error"] = f"{type(error).__name__}: {error}"
                        result["ulog_files"] = sorted(str(p.relative_to(run)) for p in (run / "storage/log").rglob("*.ulg"))
                        command("shutdown")
                        process.wait(timeout=10)
                    except BaseException as error:  # noqa: BLE001
                        result["teardown_error"] = f"{type(error).__name__}: {error}"
                if "teardown_error" in result:
                    for sig, wait_s in ((signal.SIGINT, 5), (signal.SIGKILL, 5)):
                        try:
                            os.killpg(process.pid, sig)
                            process.wait(timeout=wait_s)
                            break
                        except ProcessLookupError:
                            break
                        except BaseException:  # noqa: BLE001
                            continue
            if process is not None:
                try:
                    if pi_runtime.terminate_owned_residue(process.pid):
                        result["teardown_error"] = "owned process group survived launcher exit"
                except BaseException as error:  # noqa: BLE001
                    result["teardown_error"] = f"residue check: {error}"
            result["clean_exit"] = process is not None and process.returncode is not None and \
                pi_runtime.teardown_confirmed(process.returncode, (run / "px4.log").read_text(), "teardown_error" in result)
            result["px4_running_after"] = subprocess.run(["pgrep", "-x", "px4"], capture_output=True).returncode == 0
            (run / "result.json").write_text(json.dumps(result, indent=1))
    emit("RESULT", {k: v for k, v in result.items() if k not in ("snapshots",)})
    ok = result["ready"] and result["clean_exit"] and result.get("final_disarmed") and "error" not in result
    return 0 if ok else 1


def _utc_now():
    import datetime
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", required=True, choices=MODES)
    ap.add_argument("--profile", required=True, choices=(TASK035_PROFILE,),
                    help="Pi build profile in pi_build_profiles.json; A2 accepts only W1H")
    ap.add_argument("--l3-dry-run-elf", choices=(L3_W1H_ELF_SHA256,),
                    help="A2 ladder L3 only (dry-run): start the L2-verified W1H ELF before the L4 freeze pins it")
    ap.add_argument("--build", type=Path, required=True)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--peer", required=True)
    ap.add_argument("--params-json", required=True)
    ap.add_argument("--evidence-params", required=True, help="comma-separated parameter names for the preflight")
    a = ap.parse_args(argv)
    params = json.loads(a.params_json)
    if not isinstance(params, dict) or not all(isinstance(v, (int, float)) for v in params.values()):
        raise SystemExit("params-json must map names to numbers")
    return execute(a.mode, a.build.resolve(), a.run.resolve(), a.peer, params,
                   [p for p in a.evidence_params.split(",") if p], profile=a.profile, l3_dry_run_elf=a.l3_dry_run_elf)


if __name__ == "__main__":
    sys.exit(main())
