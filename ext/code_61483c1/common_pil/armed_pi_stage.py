"""Host-side orchestration of one TASK-035 Pi stage (Stage 0 dry run or Stage 1 armed), protocol section 6.4.

The sequence below needs a granted single-owner Pi window. Every step is gated, and a failed gate stops the stage
(the Pi runner is told to STOP, which confirms Disarmed and tears PX4 down):

1. Stage the exact committed tree on the Pi (``git archive`` HEAD; clean tree required; the stage is hash-checked).
2. Start ``common_pil.pi_armed_runtime`` over ssh. It boots the pinned W1 build with the frozen W1 parameters (plus
   the two armed additions in armed mode) and reports raw preflight answers **before any MAVLink instance exists**.
3. Rebuild the evidence with the unmodified ``armed_preflight.collect_pi`` by replaying those answers (fail closed on
   any missing answer). Evaluate it against the pinned identity with the camera_trigger allowance (Ahmed's
   section 7.1 decision) and ``require_armed_params`` in armed mode. Write the evidence and the report.
4. ``armed_live check`` must pass (it re-evaluates the evidence itself).
5. Tell the Pi to start MAVLink with the scenario streams. Then ``armed_live run`` on the direct link. In armed mode
   the confirmation token is taken only from that passed ``check`` output, and only if the operator passed
   ``--armed-confirmed-by-operator``.
6. STOP the Pi runner, collect its result, and copy back its run directory (px4.log, commands, raw evidence, ULog).

    python3 -m common_pil.armed_pi_stage --mode dry-run [--armed-confirmed-by-operator]
"""
import argparse
import datetime
import hashlib
import json
import subprocess
import sys
import tarfile
import tempfile
import time
from pathlib import Path

from common_pil import armed_preflight

REPO = Path(__file__).resolve().parent.parent
PI_HOST = "user1@192.168.50.2"
# Pi build tree per registry profile (armed_preflight.PI_PROFILE selects one). W1H is built natively on the Pi from
# a fresh clean d6f12ad checkout with patches 0008/0010/0011/0012 (amendment A2); the W1 tree stays untouched.
PI_BUILDS = {"W1": "/home/user1/px4-build/task028-w1/build/scumaker_pilotpi_arm64",
             "W1H": "/home/user1/px4-build/task035-w1h-a2/build/scumaker_pilotpi_arm64"}
PI_BUILD = PI_BUILDS[armed_preflight.PI_PROFILE]
PI_RUNS = "/home/user1/px4-build/task028-runs"
STAGE_FILES = ("common_pil/__init__.py", "common_pil/pi_runtime.py", "common_pil/pi_build_profiles.json",
               "common_pil/pi_armed_runtime.py")
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5",
       "-o", "ServerAliveCountMax=3"]


class StageError(RuntimeError):
    pass


def evidence_params():
    return sorted({*armed_preflight.FROZEN_PARAMS, *armed_preflight.ARMED_PARAMS, *armed_preflight.PI_EXTRA_PARAMS})


def stage_params(mode):
    profile = armed_preflight.pi_profile()["params"]
    params = dict(profile)
    if mode == "armed":
        params.update({k: v for k, v in armed_preflight.ARMED_PARAMS.items()})
    return params


def rebuild_evidence(raw):
    """``collect_pi`` over the recorded answers; a command it asks for that was not recorded fails closed."""
    answers = raw["answers"]

    def run_module(module, *args):
        key = " ".join((module, *args))
        if key not in answers:
            raise StageError(f"preflight needs an answer that was not recorded: {key!r}")
        rc, text = answers[key]
        return rc, text
    return armed_preflight.collect_pi(run_module, raw["alias_file"], raw["binary_sha256"],
                                      now_utc=lambda: raw["collected_at_utc"])


def evaluate_for(mode, evidence):
    from common_pil.armed_live import pinned_expectation
    return armed_preflight.evaluate(evidence, pinned_expectation("pi"), require_armed_params=(mode == "armed"),
                                    accept_inert=("camera_trigger",))


TOKEN_MISSING = "--i-confirm-containment token missing or does not match this exact passed report"


def token_from_armed_check(returncode, stdout):
    """The confirmation token from a first armed-mode `check`, or None unless its only failure is the missing token."""
    try:
        rep = json.loads(stdout)
    except ValueError:
        return None
    if returncode != 2 or rep.get("failures") != [TOKEN_MISSING] or not rep.get("confirmation_token"):
        return None
    return rep["confirmation_token"]


def git(*args):
    return subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True, check=True).stdout.strip()


def stage_on_pi(commit):
    remote = f"task035/stage-{commit[:12]}"
    with tempfile.TemporaryDirectory() as d:
        tar = Path(d) / "stage.tar"
        subprocess.run(["git", "archive", "--format=tar", "-o", str(tar), commit, *STAGE_FILES], cwd=REPO, check=True)
        with tarfile.open(tar) as t:
            local = {m.name: hashlib.sha256(t.extractfile(m).read()).hexdigest() for m in t.getmembers() if m.isfile()}
        subprocess.run([*SSH, PI_HOST, f"mkdir -p ~/{remote} && tar -x -C ~/{remote}"], stdin=open(tar, "rb"), check=True)
    out = subprocess.run([*SSH, "-n", PI_HOST, f"cd ~/{remote} && sha256sum {' '.join(STAGE_FILES)}"],
                         capture_output=True, text=True, check=True).stdout
    remote_h = {line.split()[1]: line.split()[0] for line in out.splitlines()}
    if remote_h != local:
        raise StageError(f"staged tree on the Pi differs from {commit}: {remote_h} vs {local}")
    return remote, local


MAX_CLOCK_SKEW_S = 30.0


def clock_skew_s():
    """Pi clock minus host clock (the Pi 4B has no RTC; evidence freshness compares the two). Midpoint estimate."""
    t0 = time.time()
    out = subprocess.run([*SSH, "-n", PI_HOST, "date +%s.%N"], capture_output=True, text=True, timeout=20, check=True)
    t1 = time.time()
    return float(out.stdout.strip()) - (t0 + t1) / 2


class PiRunner:
    def __init__(self, cmd, log_path):
        import threading
        self.log = open(log_path, "w")
        self.lock = threading.Lock()
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, text=True,
                                     bufsize=1)
        self._alive = threading.Event()
        self._stop = threading.Event()
        threading.Thread(target=self._keepalive, daemon=True).start()

    def _keepalive(self):
        """ALIVE every 1 s once started, so the Pi can tell a live host from a half-open link (it aborts after 10 s)."""
        while not self._stop.wait(1.0):
            if self._alive.is_set():
                try:
                    self.send("ALIVE", log=False)
                except (BrokenPipeError, OSError, ValueError):
                    return

    def start_keepalive(self):
        self._alive.set()

    def expect(self, tag, timeout):
        import select
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if select.select([self.proc.stdout], [], [], 0.5)[0]:
                line = self.proc.stdout.readline()
                if not line:
                    raise StageError(f"Pi runner ended while waiting for {tag}")
                self.log.write("<< " + line)
                self.log.flush()
                if line.startswith("RESULT"):
                    raise StageError(f"Pi runner finished early: {line[:400]}")
                if line.startswith(tag):
                    rest = line[len(tag):].strip()
                    return json.loads(rest) if rest else None
        raise StageError(f"timeout waiting for {tag}")

    def send(self, line, log=True):
        with self.lock:
            if log:
                self.log.write(f">> {line}\n")
            self.proc.stdin.write(line + "\n")
            self.proc.stdin.flush()

    def finish(self, timeout=120):
        import select
        try:
            self.send("STOP")
        except (BrokenPipeError, OSError, ValueError):
            pass
        result = None
        end = time.monotonic() + timeout
        while time.monotonic() < end:  # keep ALIVE going while the Pi tears down
            if not select.select([self.proc.stdout], [], [], 1.0)[0]:
                continue
            line = self.proc.stdout.readline()
            if not line:
                break
            self.log.write("<< " + line)
            if line.startswith("RESULT"):
                result = json.loads(line[len("RESULT"):].strip())
                break
        self._stop.set()
        try:
            with self.lock:
                self.proc.stdin.close()
            self.proc.wait(timeout=30)
        except Exception:  # noqa: BLE001
            self.proc.kill()
        self.log.close()
        return result


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", required=True, choices=("dry-run", "armed"))
    ap.add_argument("--armed-confirmed-by-operator", action="store_true",
                    help="armed mode only: the operator confirms the containment decision; the token is then taken "
                         "from this stage's own passed `armed_live check`")
    a = ap.parse_args(argv)
    if a.mode == "armed" and not a.armed_confirmed_by_operator:
        raise SystemExit("armed mode needs --armed-confirmed-by-operator")
    if git("status", "--porcelain", "--", "common_pil"):
        raise SystemExit("uncommitted changes under common_pil/; refusing")
    commit = git("rev-parse", "HEAD")
    utc = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    stage_id = f"pi-{a.mode}-{utc}"
    out = REPO / "evidence" / "runs" / "task035" / f"stage-{stage_id}"
    out.mkdir(parents=True, exist_ok=False)
    summary = {"kind": "task035_pi_stage_summary", "mode": a.mode, "source_commit": commit, "stage_id": stage_id,
               "gates": {}}

    def save():
        (out / "stage_summary.json").write_text(json.dumps(summary, indent=1, sort_keys=True) + "\n")

    runner = None
    pi_run = f"{PI_RUNS}/task035-{a.mode}-{utc}"
    try:
        skew = clock_skew_s()
        summary["clock_skew_pi_minus_host_s"] = skew
        summary["gates"]["clock_skew_within_30s"] = abs(skew) <= MAX_CLOCK_SKEW_S
        if abs(skew) > MAX_CLOCK_SKEW_S:
            raise StageError(f"Pi clock differs from the host by {skew:.1f} s (limit {MAX_CLOCK_SKEW_S:.0f} s)")
        remote, hashes = stage_on_pi(commit)
        summary["gates"]["staged_tree_matches_commit"] = True
        summary["stage_hashes"] = hashes
        params = stage_params(a.mode)
        summary["params_applied"] = params
        cmd = [*SSH, PI_HOST, f"cd ~/{remote} && exec python3 -m common_pil.pi_armed_runtime --mode {a.mode} "
               f"--profile {armed_preflight.PI_PROFILE} --build {PI_BUILD} --run {pi_run} --peer 192.168.50.1 --params-json '{json.dumps(params)}' "
               f"--evidence-params {','.join(evidence_params())}"]
        runner = PiRunner(cmd, out / "pi_runner_console.txt")
        runner.expect("STARTED", 30)
        raw = runner.expect("EVIDENCE", 60)
        runner.start_keepalive()
        summary["evidence_received_host_utc"] = datetime.datetime.now(datetime.timezone.utc).isoformat()
        (out / "pi_evidence_raw.json").write_text(json.dumps(raw, indent=1, sort_keys=True) + "\n")
        evidence = rebuild_evidence(raw)
        report = evaluate_for(a.mode, evidence)
        ev_path, rep_path = out / "preflight_evidence_input.json", out / "preflight_report_input.json"
        ev_path.write_text(json.dumps(evidence, indent=2, sort_keys=True) + "\n")
        rep_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
        summary["gates"]["containment_preflight_passed"] = bool(report["passed"])
        summary["preflight_failed_checks"] = [c["id"] for c in report["checks"] if c["gating"] and not c["passed"]]
        summary["inert_allowances_applied"] = report.get("inert_allowances_applied")
        if not report["passed"]:
            raise StageError(f"containment preflight failed: {summary['preflight_failed_checks']}")
        live = [sys.executable, "-m", "common_pil.armed_live"]
        common = ["--platform", "pi", "--mode", a.mode, "--preflight-evidence", str(ev_path),
                  "--preflight-report", str(rep_path), "--accept-inert-camera-trigger"]
        chk = subprocess.run([*live, "check", *common], cwd=REPO, capture_output=True, text=True)
        (out / "armed_live_check.txt").write_text(chk.stdout + chk.stderr)
        token = None
        if a.mode == "armed":
            # In armed mode `check` refuses without the token but prints it for a passed report (protocol 6.2). Take it
            # only if the missing token is the SOLE failure, then require a second `check` WITH it to pass.
            token = token_from_armed_check(chk.returncode, chk.stdout)
            if token is None:
                summary["gates"]["armed_live_check_passed"] = False
                raise StageError("armed_live check refused for a reason other than the missing token")
            chk = subprocess.run([*live, "check", *common, "--i-confirm-containment", token], cwd=REPO,
                                 capture_output=True, text=True)
            (out / "armed_live_check_with_token.txt").write_text(chk.stdout + chk.stderr)
        summary["gates"]["armed_live_check_passed"] = chk.returncode == 0
        if chk.returncode != 0:
            raise StageError("armed_live check refused")
        runner.send("MAVLINK")
        ready = runner.expect("MAVLINK_READY", 40)
        (out / "pi_mavlink_streams.txt").write_text(ready["streams_raw"])
        summary["gates"]["mavlink_ready"] = True
        extra = ["--i-confirm-containment", token] if a.mode == "armed" else []
        run = subprocess.run([*live, "run", *common, *extra, "--out-dir", str(out / "live"), "--repo-commit", commit],
                             cwd=REPO, capture_output=True, text=True, timeout=400)
        (out / "armed_live_run.txt").write_text(run.stdout + run.stderr)
        summary["armed_live_exit_code"] = run.returncode
    except Exception as e:  # noqa: BLE001
        summary["error"] = f"{type(e).__name__}: {e}"
    finally:
        if runner is not None:
            summary["pi_result"] = runner.finish()
            try:
                got = subprocess.run(["scp", "-q", "-r", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
                                      f"{PI_HOST}:{pi_run}", str(out / "pi_run")], capture_output=True, text=True,
                                     timeout=300)
            except subprocess.TimeoutExpired:
                got = subprocess.CompletedProcess([], 1)
            summary["pi_run_copied"] = got.returncode == 0
        pr = summary.get("pi_result") or {}
        summary["gates"]["pi_teardown_clean"] = bool(pr.get("clean_exit")) and not pr.get("px4_running_after", True)
        summary["gates"]["pi_final_disarmed"] = bool(pr.get("final_disarmed"))
        save()
    print(json.dumps(summary, indent=1, sort_keys=True)[:4000])
    ok = "error" not in summary and summary.get("armed_live_exit_code") == 0 and all(summary["gates"].values())
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
