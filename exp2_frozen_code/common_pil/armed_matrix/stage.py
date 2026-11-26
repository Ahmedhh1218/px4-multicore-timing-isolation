"""Host-side orchestration of one `rq4-mx-1` attempt, and the campaign loop around it. HOST-TESTED ONLY IN ITS PURE
PARTS: nothing in this module has ever run against a real Pi, and it needs a single-owner hardware window granted by
the TASK-037 lead (docs/MSC_PROGRAMME_STATUS.md, window log) plus Ahmed's confirmation of the design's safety gates.

One attempt reuses TASK-035's reviewed flow (`armed_pi_stage`: staging, replayed preflight evidence, `armed_live`
check/run with its arm guard) unchanged, and adds only what the design declares:

* PX4's Pi-side runner is started under an inherited `taskset -c 0,1` in BOTH conditions;
* a second, independent ssh session (`pi_session`) gates on a quiet cool Pi, records platform evidence, and (BW)
  runs the TASK-034 MB1 co-runner on CPUs 2-3, released by GO after MAVLINK_READY and stopped after the scenario;
* the attempt directory gets a hash-linked `attempt_result.json` from `evidence.write_attempt_result`.

Stage order is enforced here, not by convention: M1 needs a fully accepted M0, MX needs a passing pilot report and
Ahmed's typed P6 token. Clearing a STOP is a separate, human-approved command and never runs an attempt.

    python3 -m common_pil.armed_matrix.stage run --stage M0 --root DIR --window W-YYYY-MM-DD-NAME
    python3 -m common_pil.armed_matrix.stage run --stage M1 --root DIR --window W-... --m0-root DIR --armed-confirmed-by-operator
    python3 -m common_pil.armed_matrix.stage run --stage MX --root DIR --window W-... --m0-root DIR --m1-root DIR --pilot-report FILE --p6-approval P6-... --armed-confirmed-by-operator
    python3 -m common_pil.armed_matrix.stage recover  --stage MX --root DIR
    python3 -m common_pil.armed_matrix.stage diagnose --stage MX --root DIR --diagnosis FILE
    python3 -m common_pil.armed_matrix.stage clear    --stage MX --root DIR --diagnosis FILE --approve APPROVE-...
"""
import argparse
import datetime
import hashlib
import json
import os
import select
import signal
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
from pathlib import Path

from common_pil import armed_pi_stage as aps
from common_pil.armed_matrix import design, evidence

REPO = design.REPO
STAGE_FILES = (*aps.STAGE_FILES, "common_pil/armed_matrix/__init__.py", "common_pil/armed_matrix/pi_session.py",
               "common_pil/membw/__init__.py", "common_pil/membw/pi_membw.py", "common_pil/membw/mb1.c",
               "common_pil/membw/mb1_spec.json", "common_pil/membw/mb_placements_v2.json")
PX4_TASKSET = "taskset -c 0,1"
ARMED_LIVE_TIMEOUT_S = 400
ARMED_LIVE_INTERRUPT_GRACE_S = 90


def stage_on_pi(commit, files=STAGE_FILES):
    remote = f"task035/mx-{commit[:12]}"
    with tempfile.TemporaryDirectory() as d:
        tar = Path(d) / "stage.tar"
        subprocess.run(["git", "archive", "--format=tar", "-o", str(tar), commit, *files], cwd=REPO, check=True)
        with tarfile.open(tar) as t:
            local = {m.name: hashlib.sha256(t.extractfile(m).read()).hexdigest() for m in t.getmembers() if m.isfile()}
        subprocess.run([*aps.SSH, aps.PI_HOST, f"mkdir -p ~/{remote} && tar -x -C ~/{remote}"], stdin=open(tar, "rb"),
                       check=True)
    out = subprocess.run([*aps.SSH, "-n", aps.PI_HOST, f"cd ~/{remote} && sha256sum {' '.join(files)}"],
                         capture_output=True, text=True, check=True).stdout
    remote_h = {line.split()[1]: line.split()[0] for line in out.splitlines()}
    if remote_h != local:
        raise aps.StageError(f"staged tree on the Pi differs from {commit}")
    return remote, local


def runner_command(remote, mode, pi_run, params):
    """The unchanged TASK-035 PX4 runner, under an inherited CPU-affinity prefix (PX4 and its clients inherit it)."""
    return [*aps.SSH, aps.PI_HOST,
            f"cd ~/{remote} && exec {PX4_TASKSET} python3 -m common_pil.pi_armed_runtime --mode {mode} "
            f"--profile {aps.armed_preflight.PI_PROFILE} --build {aps.PI_BUILD} --run {pi_run} --peer 192.168.50.1 --params-json '{json.dumps(params)}' "
            f"--evidence-params {','.join(aps.evidence_params())}"]


def platform_command(remote, condition, platform_dir):
    return [*aps.SSH, aps.PI_HOST,
            f"cd ~/{remote} && exec python3 -m common_pil.armed_matrix.pi_session --condition {condition} "
            f"--run-dir {platform_dir} --stage-dir ~/{remote}/common_pil/membw"]


def run_armed_live(cmd, *, timeout_s=ARMED_LIVE_TIMEOUT_S, grace_s=ARMED_LIVE_INTERRUPT_GRACE_S, popen=subprocess.Popen):
    """Run `armed_live run`. On a timeout it gets SIGINT first (its own operator-abort ladder: graceful land, bounded
    force disarm, log and manifest written) and is killed only if it ignores that. Returns (returncode, output,
    timed_out). A kill would skip the ladder and leave no log."""
    proc = popen(cmd, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        out, _ = proc.communicate(timeout=timeout_s)
        return proc.returncode, out, False
    except KeyboardInterrupt:  # an interrupt of this process must reach armed_live's own ladder, never orphan it
        proc.send_signal(signal.SIGINT)
        try:
            proc.communicate(timeout=grace_s)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.communicate()
        raise
    except subprocess.TimeoutExpired:
        proc.send_signal(signal.SIGINT)
        try:
            out, _ = proc.communicate(timeout=grace_s)
        except subprocess.TimeoutExpired:
            proc.kill()
            out, _ = proc.communicate()
        return proc.returncode, out, True


def finish_both(runner, platform):
    """Send STOP to the PX4 runner (which disarms and tears PX4 down) and to the platform session AT THE SAME TIME, and
    wait for both. Neither can delay or skip the other, and an exception in one is captured, not raised."""
    results, errors = {}, {}

    def work(name, handle):
        try:
            results[name] = handle.finish()
        except BaseException as e:  # noqa: BLE001
            results[name], errors[name] = None, f"{type(e).__name__}: {e}"
    threads = [threading.Thread(target=work, args=(n, h)) for n, h in (("runner", runner), ("platform", platform))
               if h is not None]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return results.get("runner"), results.get("platform"), errors


def _scp(src, dst, timeout=300):
    try:
        got = subprocess.run(["scp", "-q", "-r", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", src, str(dst)],
                             capture_output=True, text=True, timeout=timeout)
        return got.returncode == 0
    except Exception:  # noqa: BLE001
        return False


class LineRunner(aps.PiRunner):
    """`PiRunner` with a line reader that cannot strand a line.

    The base class waits with `select` on the pipe and then calls `readline` on a buffered text wrapper. When two
    lines arrive in one read (the C0 platform session prints QUIET and READY back to back) the wrapper keeps the second
    in its own buffer, `select` sees nothing more on the pipe, and that line is only returned when further data
    arrives. For the platform session that meant the host never saw READY, so never started its keepalive, and the Pi
    session aborted after its 10 s host-silence limit (M0 attempt `m0-b01-C0-a1`, 2026-09-28). This class reads the raw
    file descriptor into its own buffer and never touches the wrapper."""

    def __init__(self, cmd, log_path, reap_grace_s=30.0):
        super().__init__(cmd, log_path)
        self._closed, self._buf, self._fd, self._keepalive_thread = False, b"", None, None
        self.reap_grace_s = reap_grace_s
        try:
            self._fd = self.proc.stdout.fileno()
            # the base class starts its keepalive thread without keeping a reference; find it so close() can join it
            self._keepalive_thread = next(
                (t for t in threading.enumerate() if getattr(t, "_target", None) == self._keepalive), None)
        except BaseException:  # noqa: BLE001 -- never leave the ssh process or its thread behind
            self.close()
            raise

    def _line(self, timeout):
        """Next complete line (str); '' on end of stream; None on timeout."""
        end = time.monotonic() + timeout
        while True:
            i = self._buf.find(b"\n")
            if i >= 0:
                line, self._buf = self._buf[:i + 1], self._buf[i + 1:]
                return line.decode(errors="replace")
            left = end - time.monotonic()
            if left <= 0:
                return None
            if select.select([self._fd], [], [], min(left, 0.5))[0]:
                chunk = os.read(self._fd, 65536)
                if not chunk:
                    rest, self._buf = self._buf, b""
                    return rest.decode(errors="replace")
                self._buf += chunk

    def expect(self, tag, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self._line(min(0.5, max(0.0, end - time.monotonic())))
            if line is None:
                continue
            if line == "":
                raise aps.StageError(f"Pi runner ended while waiting for {tag}")
            self.log.write("<< " + line)
            self.log.flush()
            if line.startswith("RESULT"):
                raise aps.StageError(f"Pi runner finished early: {line[:400]}")
            if line.startswith(tag):
                rest = line[len(tag):].strip()
                return json.loads(rest) if rest else None
        raise aps.StageError(f"timeout waiting for {tag}")

    def close(self):
        """Idempotent teardown of everything this reader owns, whatever happened before: stop the keepalive, close the
        pipes, reap the ssh process (killing it if it will not exit) and close the log. Every step is guarded so a
        failure in one cannot skip the next."""
        if self._closed:
            return
        self._closed = True
        self._stop.set()  # the keepalive thread exits within its 1 s wait
        try:
            if self.lock.acquire(timeout=2.0):  # a stuck writer holds the lock: fall through to the kill instead
                try:
                    self.proc.stdin.close()
                finally:
                    self.lock.release()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.proc.wait(timeout=self.reap_grace_s)
        except BaseException:  # noqa: BLE001 -- includes TimeoutExpired: it would not exit, so kill and reap it
            try:
                self.proc.kill()
                self.proc.wait(timeout=10)
            except Exception:  # noqa: BLE001
                pass
        try:
            self.proc.stdout.close()
        except Exception:  # noqa: BLE001
            pass
        if self._keepalive_thread is not None:
            self._keepalive_thread.join(timeout=3.0)
        try:
            self.log.close()
        except Exception:  # noqa: BLE001
            pass

    def finish(self, timeout=120):
        """STOP the Pi session, wait for its RESULT, and ALWAYS run `close` (also when the RESULT is malformed JSON or
        anything else raises); the exception is then re-raised for `finish_both` to record."""
        if self._closed:
            return None
        result, failure = None, None
        try:
            try:
                self.send("STOP")
            except (BrokenPipeError, OSError, ValueError):
                pass
            end = time.monotonic() + timeout
            while time.monotonic() < end:  # keep ALIVE going while the Pi tears down
                line = self._line(1.0)
                if line is None:
                    continue
                if line == "":
                    break
                self.log.write("<< " + line)
                if line.startswith("RESULT"):
                    result = json.loads(line[len("RESULT"):].strip())
                    if not isinstance(result, dict):
                        result = None
                        raise ValueError("the Pi session's RESULT is not a JSON object")
                    break
        except BaseException as e:  # noqa: BLE001
            failure = e
        finally:
            self.close()
        if failure is not None:
            raise failure
        return result


def run_attempt(spec, digest, stage, row, attempt_n, root, *, window, armed_confirmed=False, log=print):
    """Run one attempt of one slot and always leave a readable attempt_result.json with a terminal status."""
    cfg = design.stage_cfg(spec, stage)
    mode = cfg["run_mode"]
    if mode == "armed" and not armed_confirmed:
        raise SystemExit("armed stages need --armed-confirmed-by-operator")
    if not design.WINDOW_RE.match(window or ""):
        raise SystemExit("--window must name the granted TASK-037 window, like W-2026-09-30-RQ4-MX-M0M1")
    design.verify_scenario(spec)
    if aps.git("status", "--porcelain", "--", "common_pil", "evidence/task035"):
        raise SystemExit("uncommitted changes under common_pil/ or evidence/task035; refusing")
    commit = aps.git("rev-parse", "HEAD")
    utc = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out = Path(root) / f"{row['slot']}-a{attempt_n}"
    out.mkdir(parents=True, exist_ok=False)
    condition = row["condition"]
    summary = {"kind": "task035_mx_stage_summary", "matrix_version": spec["matrix_version"], "spec_sha256": digest,
               "stage": stage, "slot": row["slot"], "block": row["block"], "condition": condition,
               "attempt": attempt_n, "mode": mode, "window": window, "source_commit": commit, "gates": {}}

    def save():
        (out / "stage_summary.json").write_text(json.dumps(summary, indent=1, sort_keys=True, default=str) + "\n")

    runner = platform = None
    interrupted = None
    pi_run = f"{aps.PI_RUNS}/task035-mx-{row['slot']}-a{attempt_n}-{utc}"
    platform_dir = f"{aps.PI_RUNS}/task035-mx-{row['slot']}-a{attempt_n}-{utc}-platform"
    hyg = spec["run_hygiene"]
    try:
        skew = aps.clock_skew_s()
        summary["clock_skew_pi_minus_host_s"] = skew
        summary["gates"]["clock_skew_within_30s"] = abs(skew) <= aps.MAX_CLOCK_SKEW_S
        if abs(skew) > aps.MAX_CLOCK_SKEW_S:
            raise aps.StageError(f"Pi clock differs from the host by {skew:.1f} s")
        remote, hashes = stage_on_pi(commit)
        summary["gates"]["staged_tree_matches_commit"] = True
        summary["stage_hashes"] = hashes
        params = aps.stage_params(mode)
        summary["params_applied"] = params
        # 1. platform session first: quiet, cool Pi BEFORE any PX4 or co-runner load exists
        platform = LineRunner(platform_command(remote, condition, platform_dir), out / "pi_platform_console.txt")
        platform.expect("STARTED", 30)
        summary["quiet_gate"] = platform.expect("QUIET", hyg["quiet_wait_max_s"] + 180)
        ready = platform.expect("READY", 300)  # BW: MB1 build + self-test
        platform.start_keepalive()
        summary["platform_ready"] = ready
        # 2. the unchanged TASK-035 runner, pinned to CPUs 0-1
        runner = LineRunner(runner_command(remote, mode, pi_run, params), out / "pi_runner_console.txt")
        summary["runner_started"] = True
        runner.expect("STARTED", 30)
        raw = runner.expect("EVIDENCE", 60)
        runner.start_keepalive()
        (out / "pi_evidence_raw.json").write_text(json.dumps(raw, indent=1, sort_keys=True) + "\n")
        evd = aps.rebuild_evidence(raw)
        report = aps.evaluate_for(mode, evd)
        ev_path, rep_path = out / "preflight_evidence_input.json", out / "preflight_report_input.json"
        ev_path.write_text(json.dumps(evd, indent=2, sort_keys=True) + "\n")
        rep_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
        summary["gates"]["containment_preflight_passed"] = bool(report["passed"])
        summary["preflight_failed_checks"] = [c["id"] for c in report["checks"] if c["gating"] and not c["passed"]]
        summary["inert_allowances_applied"] = report.get("inert_allowances_applied")
        if not report["passed"]:
            raise aps.StageError(f"containment preflight failed: {summary['preflight_failed_checks']}")
        live = [sys.executable, "-m", "common_pil.armed_live"]
        common = ["--platform", "pi", "--mode", mode, "--preflight-evidence", str(ev_path),
                  "--preflight-report", str(rep_path), "--accept-inert-camera-trigger"]
        chk = subprocess.run([*live, "check", *common], cwd=REPO, capture_output=True, text=True)
        (out / "armed_live_check.txt").write_text(chk.stdout + chk.stderr)
        token = None
        if mode == "armed":
            token = aps.token_from_armed_check(chk.returncode, chk.stdout)
            if token is None:
                summary["gates"]["armed_live_check_passed"] = False
                raise aps.StageError("armed_live check refused for a reason other than the missing token")
            chk = subprocess.run([*live, "check", *common, "--i-confirm-containment", token], cwd=REPO,
                                 capture_output=True, text=True)
            (out / "armed_live_check_with_token.txt").write_text(chk.stdout + chk.stderr)
        summary["gates"]["armed_live_check_passed"] = chk.returncode == 0
        if chk.returncode != 0:
            raise aps.StageError("armed_live check refused")
        runner.send("MAVLINK")
        ready_mav = runner.expect("MAVLINK_READY", 40)
        (out / "pi_mavlink_streams.txt").write_text(ready_mav["streams_raw"])
        summary["gates"]["mavlink_ready"] = True
        # 3. GO for the co-runner strictly after MAVLINK_READY and strictly before the scenario starts
        summary["go_sent_host_monotonic"] = time.monotonic()
        platform.send("GO")
        summary["go_ack"] = platform.expect("GO_ACK", 60)
        summary["go_acked_host_monotonic"] = time.monotonic()
        extra = ["--i-confirm-containment", token] if mode == "armed" else []
        summary["armed_live_started_host_monotonic"] = time.monotonic()
        save()  # from here an armed flight may exist: the started marker must survive any crash of this process
        rc, text, timed_out = run_armed_live([*live, "run", *common, *extra, "--out-dir", str(out / "live"),
                                              "--repo-commit", commit])
        (out / "armed_live_run.txt").write_text(text or "")
        if timed_out:
            summary["armed_live_timed_out"] = True
        else:
            summary["armed_live_exit_code"] = rc
    except BaseException as e:  # noqa: BLE001 -- includes KeyboardInterrupt: teardown below always runs
        summary["error"] = f"{type(e).__name__}: {e}"
        if isinstance(e, KeyboardInterrupt):
            interrupted = e
    finally:
        # Safety first: STOP both sessions at once; the PX4 runner's STOP is what disarms and tears PX4 down.
        pr, pres, errors = finish_both(runner, platform)
        if errors:
            summary["finish_errors"] = errors
        summary["pi_result"] = pr
        if platform is not None:
            (out / "platform").mkdir(exist_ok=True)
            if pres is not None:
                (out / "platform" / "platform_session.json").write_text(
                    json.dumps(pres, indent=1, sort_keys=True, default=str) + "\n")
            summary["co_runner_copied"] = _scp(f"{aps.PI_HOST}:{platform_dir}/co_runner", out / "co_runner")
        if runner is not None:
            summary["pi_run_copied"] = _scp(f"{aps.PI_HOST}:{pi_run}", out / "pi_run")
        pr = summary.get("pi_result") or {}
        summary["gates"]["pi_teardown_clean"] = bool(pr.get("clean_exit")) and not pr.get("px4_running_after", True)
        summary["gates"]["pi_final_disarmed"] = bool(pr.get("final_disarmed"))
        save()
    res = evidence.write_attempt_result(out, spec, digest, stage, row, attempt_n)
    if interrupted is not None:
        raise interrupted
    return res


def _cleared(root):
    return design.cleared_attempts(root)


def require_predecessors(spec, digest, stage, *, m0_root=None, m1_root=None, pilot_report=None, p6_approval=None):
    """Stage order enforced by the tool: M1 needs every M0 slot ACCEPTED (and no STOP); MX needs a pilot report that is
    RECOMPUTED here from the M0 and M1 campaign roots (never trusted as a file), that passed its computed gates for THIS
    spec, that equals the supplied file, and Ahmed's typed P6 token bound to that exact file."""
    from common_pil.armed_matrix import analysis
    if stage == "M0":
        return
    if stage == "M1":
        if not m0_root:
            raise design.Stop("M1 needs --m0-root (the completed M0 campaign)")
        _s, _d, sched, attempts = analysis.load_campaign(m0_root, "M0", spec, digest, require_frozen=True)
        if any(a["status"] == "STOPPED" for a in attempts) or not all(
                any(a["slot"] == r["slot"] and a["status"] == "ACCEPTED" for a in attempts) for r in sched):
            raise design.Stop("M0 is not fully ACCEPTED: M1 may not start")
        return
    if not (m0_root and m1_root and pilot_report and p6_approval):
        raise design.Stop("MX needs --m0-root, --m1-root, --pilot-report and --p6-approval (Ahmed's typed token)")
    recomputed = analysis.pilot_report(analysis.load_campaign(m0_root, "M0", spec, digest, require_frozen=True),
                                       analysis.load_campaign(m1_root, "M1", spec, digest, require_frozen=True))
    if recomputed.get("spec_sha256") != digest or recomputed.get("computed_gates_pass") is not True:
        raise design.Stop("the pilot report recomputed from the M0/M1 roots did not pass for this spec")
    if json.loads(json.dumps(recomputed)) != json.loads(Path(pilot_report).read_text()):
        raise design.Stop("the pilot report on disk differs from a recomputation from the M0/M1 roots")
    if p6_approval != design.p6_token(pilot_report):
        raise design.Stop("the P6 approval does not match this exact pilot report")


def recover(root, spec, digest, stage, sched):
    """Classify orphaned attempt directories (the orchestrator died before writing attempt_result.json) from their
    files, so the root can be read again. A started armed_live with no exit code is a STOP, as always."""
    rows = {r["slot"]: r for r in sched}
    done = []
    for d in sorted(p for p in Path(root).iterdir() if p.is_dir()):
        m = design.SLOT_RE.match(d.name)
        if not m or m.group(1) not in rows:
            raise design.Stop(f"attempt directory {d.name} matches no scheduled slot")
        if (d / design.RESULT_NAME).is_file():
            continue
        done.append(evidence.write_attempt_result(d, spec, digest, stage, rows[m.group(1)], int(m.group(2)))["slot"])
    return done


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--stage", required=True, choices=design.STAGES)
    r.add_argument("--root", required=True, type=Path)
    r.add_argument("--window", required=True, help="the TASK-037 hardware window id granting this run")
    r.add_argument("--armed-confirmed-by-operator", action="store_true")
    r.add_argument("--m0-root", type=Path)
    r.add_argument("--m1-root", type=Path)
    r.add_argument("--pilot-report", type=Path)
    r.add_argument("--p6-approval")
    r.add_argument("--max-attempts", type=int, default=1, help="attempts to run before returning (default 1)")
    rc = sub.add_parser("recover")
    rc.add_argument("--stage", required=True, choices=design.STAGES)
    rc.add_argument("--root", required=True, type=Path)
    for name in ("diagnose", "clear"):
        c = sub.add_parser(name)
        c.add_argument("--stage", required=True, choices=design.STAGES)
        c.add_argument("--root", required=True, type=Path)
        c.add_argument("--diagnosis", required=True, type=Path)
        if name == "clear":
            c.add_argument("--approve", required=True)
    a = ap.parse_args(argv)
    spec, digest = design.load_spec()
    design.verify_pins(spec, require_frozen=True)
    design.verify_scenario(spec)
    sched = design.campaign_schedule(spec, a.stage)
    design.bind_campaign(a.root, digest, a.stage, sched)
    if a.cmd == "recover":
        print(json.dumps({"classified": recover(a.root, spec, digest, a.stage, sched)}))
        return 0
    by_slot = design.read_attempts(a.root, sched, digest)
    if a.cmd == "diagnose":
        names, token = design.diagnosis_preview(by_slot, a.diagnosis, a.root)
        print(json.dumps({"names": names, "approval_token": token,
                          "note": "read the diagnosis first; the token clears these attempts only"}, indent=1))
        return 0
    if a.cmd == "clear":
        print(json.dumps({"cleared": design.record_diagnosis(a.root, by_slot, a.diagnosis, a.approve)}))
        return 0
    require_predecessors(spec, digest, a.stage, m0_root=a.m0_root, m1_root=a.m1_root, pilot_report=a.pilot_report,
                         p6_approval=a.p6_approval)
    ran = 0
    while ran < a.max_attempts:
        by_slot = design.read_attempts(a.root, sched, digest)
        nxt = design.next_action(spec, sched, by_slot, _cleared(a.root))
        if nxt is None:
            print("every slot is closed")
            return 0
        row, n = nxt
        res = run_attempt(spec, digest, a.stage, row, n, a.root, window=a.window,
                          armed_confirmed=a.armed_confirmed_by_operator)
        print(json.dumps({k: res[k] for k in ("slot", "attempt", "status", "blockers", "stop_reasons")}, indent=1))
        ran += 1
        if res["status"] == "STOPPED":
            return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
