"""Pi-side bounded unarmed bring-up; exclusively owns one PX4 process.

Generated storage/startup artifacts are task-local. This is a bring-up tool,
not the repeated S1 experiment or a qualification/arming procedure.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import select
import shutil
import signal
import subprocess
import time

PROFILE_PATH = Path(__file__).with_name('pi_build_profiles.json')


KNOWN_TARGETS = ('pi4', 'imx8mp')  # = common_pil/targets.json (a test ties them)


def tool_sha256(name):
    """Plan 41.67 (amendment mb-11i-a1): sha256 of the executable `name` resolves to on PATH (None if absent/unreadable)."""
    path = shutil.which(name)
    if not path:
        return None
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except OSError:
        return None


def target_profile(base, compatible_path=Path('/proc/device-tree/compatible')):
    """TASK-043 i.MX port: the build-profile name for the board this runs on. The Pi keeps 'W1'/'W1H'; the NXP
    i.MX 8M Plus uses its own native builds 'W1-imx8mp'/'W1H-imx8mp' (same source, different compiler, own pins).
    Only a missing device tree means "host"; an unreadable or empty one, an unknown board or an unknown
    $TASK043_TARGET is an error; $TASK043_TARGET must agree with the device tree when both exist; an explicitly
    suffixed profile must match the effective target. Self-contained (staged flat onto targets); common_pil/targets.py
    holds the same rule, a test ties them."""
    try:
        compat = set(compatible_path.read_bytes().split(b'\0'))
    except FileNotFoundError:
        compat = None
    if compat is None:
        board = None
    else:
        compat.discard(b'')
        if b'fsl,imx8mp' in compat:
            board = 'imx8mp'
        elif compat & {b'raspberrypi,4-model-b', b'brcm,bcm2711'}:
            board = 'pi4'
        else:  # empty, or a board of no registered target: never fall back to the Pi's pins (fail closed)
            raise ValueError(f'unknown target board {sorted(compat)}; known: Raspberry Pi 4, NXP i.MX 8M Plus')
    env = os.environ.get('TASK043_TARGET')
    if env and env not in KNOWN_TARGETS:
        raise ValueError(f'TASK043_TARGET={env!r} is not a known target')
    if env and board and env != board:
        raise ValueError(f'TASK043_TARGET={env} but this board is {board}')
    effective = env or board or 'pi4'
    if base.endswith('-imx8mp'):
        if effective != 'imx8mp':
            raise ValueError(f'profile {base} belongs to the i.MX 8M Plus, not to {effective}')
        return base
    return base + ('-imx8mp' if effective == 'imx8mp' else '')


def profile_config(name, path=PROFILE_PATH):
    profiles = json.loads(path.read_text())
    if profiles.get('profile_version') != 'task028-pi-profiles-1':
        raise ValueError('unsupported Pi build-profile registry')
    try:
        config = profiles['profiles'][target_profile(name)]  # TASK-043: the i.MX board's own pins; the Pi's unchanged
    except (KeyError, TypeError):
        raise ValueError('unknown Pi build profile') from None
    required = {'binary_sha256', 'common_patch_set', 'params', 'claim_boundary'}
    if set(config) != required or not re.fullmatch(r'[0-9a-f]{64}', config['binary_sha256']):
        raise ValueError('malformed Pi build profile')
    expected_params = {'SYS_AUTOSTART', 'SYS_HITL', 'EKF2_MULTI_IMU',
                       'EKF2_PREDICT_US', 'IMU_GYRO_RATEMAX', 'SENS_IMU_MODE'}
    if set(config['params']) != expected_params:
        raise ValueError('Pi build profile parameter set is not exact')
    patches = config['common_patch_set']
    if (not isinstance(patches, list) or len(patches) != len(set(patches))
            or any(not re.fullmatch(r'[0-9]{4}', x) for x in patches)):
        raise ValueError('malformed Pi build profile patch set')
    return config


_W1 = profile_config('W1')
BINARY_SHA = _W1['binary_sha256']
PARAMS = {k: v for k, v in _W1['params'].items() if k != 'SENS_IMU_MODE'}
# Source-backed parity with the live STM32 configuration documented in
# TASK-027 section 57.7 (SENS_IMU_MODE=0). The frozen common scenario omitted
# this routing parameter. Keep that omission explicit until contract revision;
# these runs cannot become primary results merely by passing bring-up.
STARTUP_PARITY_PARAMS = {'SENS_IMU_MODE': 0}
INSTANCE = 28
DIAGNOSTIC_COMMANDS = (
    ('ekf2', 'status'), ('sensors', 'status'), ('logger', 'status'),
    ('listener', 'estimator_status', '-n', '1'),
    ('listener', 'vehicle_attitude', '-n', '1'),
    ('listener', 'vehicle_magnetometer', '-n', '1'),
    ('listener', 'vehicle_imu', '-n', '1'),
)


def render_wrapper(build, run, params=None):
    # No shell interpolation of user-controlled metacharacters or whitespace.
    for p in (build, run):
        if any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/_-.' for c in str(p)):
            raise ValueError('shell-safe absolute paths required')
        if not p.is_absolute():
            raise ValueError('absolute paths required')
    params = params or {**PARAMS, **STARTUP_PARITY_PARAMS}
    setters = '\n'.join(f'param set {key} {value} || exit 1' for key, value in params.items())
    return f'''#!/bin/sh
. {build}/bin/px4-alias.sh "$1"
_set() {{
    case "$1" in
        +*|-*) command set "$@" ;;
        R) R="{run}/" ;;
        *) export "$1=$2" ;;
    esac
}}
param select {run}/eeprom/params.bson || exit 1
{setters}
param set SYS_PARAM_VER 1 || exit 1
param save || exit 1
. {run}/etc/init.d/rcS "$1" || exit 1
: > {run}/startup_complete
'''


def adapt_startup(text, run):
    # Applied only to freshly copied ROMFS scripts, never original build/source.
    return (text.replace('/fs/microsd', str(run / 'storage'))
            .replace('/fs/mtd_params', str(run / 'eeprom/params.bson'))
            .replace('/fs/mtd_caldata', str(run / 'eeprom/no_caldata.bson'))
            .replace('/etc/init.d', str(run / 'etc/init.d')))


def teardown_confirmed(returncode, text, teardown_error=False):
    return returncode == 0 and 'Exiting NOW.' in text and not teardown_error


def terminate_owned_residue(pgid):
    """After waiting for our session leader, remove only its surviving group.

    Returns True if residue was observed: cleanup cannot be labelled graceful.
    The group may exit between the existence probe and signal.
    """
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    return True


def command_output(stdout, daemon_log, offset):
    # PX4_INFO may arrive through client IPC, while plain printf from module
    # status methods stays on daemon stdout. Both observation paths are needed.
    with daemon_log.open('rb') as log:
        log.seek(offset)
        return stdout + log.read().decode(errors='replace')


def prepare(build, run, expected_binary_sha=BINARY_SHA, params=None):
    build, run = build.resolve(), run.resolve()
    allowed = (Path.home() / 'px4-build/task028-runs').resolve()
    if run == allowed or allowed not in run.parents or run.exists():
        raise ValueError('fresh directory under ~/px4-build/task028-runs required')
    if Path('/dev/mmcsd0').exists() or Path('/fs').exists():
        raise ValueError('unexpected physical/global storage; refuse startup')
    binary = build / 'bin/px4'
    if hashlib.sha256(binary.read_bytes()).hexdigest() != expected_binary_sha:
        raise ValueError('unreviewed build identity')
    validate_storage_config((build / 'boardconfig').read_text())
    wrapper_text = render_wrapper(build, run, params)
    run.mkdir(parents=True, mode=0o700)
    for name in ('storage', 'eeprom'):
        (run / name).mkdir()
    shutil.copytree(build / 'etc', run / 'etc')
    for path in (run / 'etc/init.d').rglob('*'):
        if path.is_file():
            path.write_text(adapt_startup(path.read_text(), run))
    rcs = run / 'etc/init.d/rcS'
    text = rcs.read_text()
    # Preserve file-backed dataman behavior but use an owned file path.
    needle = '\t\t\tdataman start\n'
    if text.count(needle) != 1:
        raise ValueError('unexpected stock dataman startup shape')
    rcs.write_text(text.replace(needle, f'\t\t\tdataman start -f {run}/storage/dataman\n'))
    wrapper = run / 'startup.sh'
    wrapper.write_text(wrapper_text)
    return binary, wrapper


def validate_storage_config(text):
    roots = [line for line in text.splitlines() if line.startswith('CONFIG_BOARD_ROOT_PATH=')]
    if roots != ['CONFIG_BOARD_ROOT_PATH="storage"']:
        raise ValueError('compiled board storage root must be the owned relative storage directory')


def logger_ready(output, root):
    # "Not logging" is normal for the unchanged unarmed stock logging mode.
    # The module must nevertheless be running and have created its owned root.
    return ('Running in mode:' in output and 'Number of subscriptions:' in output
            and root.is_dir())


PMU_PROBE_FLAGS = ['-O2', '-std=gnu11', '-Wall', '-Wextra', '-Werror']


def start_px4_pmu_probe(stage, run, intervals):
    # Built from the staged source on every run (seconds); on the co-runner cores, own session, output line-buffered.
    binary = run / 'pmuprobe'
    subprocess.run(['gcc', *PMU_PROBE_FLAGS, '-o', str(binary), str(stage / 'pmuprobe.c')], check=True, timeout=120)
    return subprocess.Popen(['taskset', '-c', '2,3', str(binary), '0,1', '1000', str(int(intervals))],
                            stdout=(run / 'px4_pmu.txt').open('w'), stderr=subprocess.STDOUT, start_new_session=True)


def stop_px4_pmu_probe(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGTERM)
    try:
        return proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        return proc.wait(timeout=5)


def load_regulator_module():
    # TASK-041: staged flat on the Pi beside pi_membw.py; a package on the host.
    try:
        from common_pil.memreg import pi_memreg
    except ImportError:
        import pi_memreg
    return pi_memreg


def load_quota_module():
    # TASK-041 Experiment 3b (design mb-6): CPU-quota co-runners, staged flat beside pi_memreg.py.
    try:
        from common_pil.memreg import pi_quota
    except ImportError:
        import pi_quota
    return pi_quota


BURST_KINDS = ('mb1b_burst', 'mb1b_burstreg', 'mb1b_burstq')  # TASK-043 Experiment 5 (design mb-9)
MG_KINDS = ('mb1_mg', 'mb1b_mg')  # TASK-043 Experiment 10 (design mb-11): MB1 bw / mb1b under the MemGuard module


def load_memguard_module():
    # TASK-043 mb-11: staged flat on the Pi beside pi_membw.py; a package on the host.
    try:
        from common_pil.memguard import pi_memguard
    except ImportError:
        import pi_memguard
    return pi_memguard


def make_memguard_co_runner(stage, run_dir, workers, duration_s, placement, kind, seed, mg_budget, placement_registry):
    """TASK-043 mb-11: the MemGuard wrapper of kind mb1_mg (MB1 bw) or mb1b_mg (mb1b, block seed as mb-9b)."""
    mg = load_memguard_module()
    if kind == 'mb1_mg':
        return mg.memguard_bw(stage, run_dir, workers, duration_s, placement, int(mg_budget), placement_registry)
    reference = {int(k): v for k, v in json.loads((Path(stage) / 'mb1b_reference.json').read_text()).items()}
    return mg.memguard_burst(stage, run_dir, workers, duration_s, placement, int(seed), reference, int(mg_budget),
                             placement_registry)


def make_burst_co_runner(stage, run_dir, workers, duration_s, placement, kind, seed, reg_budget, quota_us,
                         quota_period_us, placement_registry):
    """TASK-043 mb-9: the pi_burst wrapper of a burst kind; its self-test reference is the staged mb1b_reference.json
    (generated from reference_burst on the host; the host gates re-check every checksum independently)."""
    try:
        from common_pil.membw import pi_burst
    except ImportError:
        import pi_burst
    reference = {int(k): v for k, v in json.loads((Path(stage) / 'mb1b_reference.json').read_text()).items()}
    if kind == 'mb1b_burstreg':
        return pi_burst.regulated(stage, run_dir, workers, duration_s, placement, seed, reference, reg_budget,
                                  placement_registry)
    if kind == 'mb1b_burstq':
        return pi_burst.quota(stage, run_dir, workers, duration_s, placement, seed, reference, quota_us, quota_period_us,
                              placement_registry)
    return pi_burst.BurstMbCoRunner(stage, run_dir, workers, duration_s, placement, seed, reference, placement_registry)


def load_co_runner_module(kind='cr1'):
    # Staged flat on the Pi (pi_corunner.py / pi_membw.py beside this file); packages on the host.
    if kind == 'cr1':
        try:
            from common_pil.co_runner import pi_corunner
        except ImportError:
            import pi_corunner
        return pi_corunner
    try:
        from common_pil.membw import pi_membw
    except ImportError:
        import pi_membw
    return pi_membw


PERF_RESET_AFTER_GO_S = 20.0  # start of the frozen 280 s measurement window


def execute(build, run, peer, port, remote_port, duration_s=60, profile='W1',
            co_runner_workers=0, placement='none', co_runner_kind='cr1', perf_window=False,
            placement_registry='mb_placements.json', positive_control_pause_ms=0, reg_budget=0, px4_pmu_probe=False,
            quota_us=0, quota_period_us=0, px4_sched=None, burst_seed=0, mg_budget=0, l2_observe=False,
            env_identity=False):
    from mavlink_profile import EVIDENCE_STREAMS, ZEROED_STREAMS, verify_profile
    import ipaddress
    ipaddress.IPv4Address(peer)
    if not all(1024 <= x <= 65535 for x in (port, remote_port)):
        raise ValueError('unprivileged ports required')
    if duration_s not in (60, 300):
        raise ValueError('only bounded 60s/300s bring-up supported')
    if subprocess.run(['pgrep', '-x', 'px4'], capture_output=True).returncode != 1:
        raise ValueError('existing PX4 process or failed process check')
    config = profile_config(profile)
    params = config['params']
    if co_runner_kind not in ('cr1', 'mb1_bw', 'mb1_cpu', 'mb1_bwreg', 'app_vid', 'app_img', 'app_vidreg', 'app_imgreg',
                              'mb1_bwq', 'app_vidq', 'app_imgq') + BURST_KINDS + MG_KINDS:
        raise ValueError('unknown co-runner kind')
    if (co_runner_kind in MG_KINDS) != bool(mg_budget) or not 0 <= int(mg_budget) <= 1000000:
        raise ValueError('a MemGuard budget is required for, and only for, the MemGuard kinds (TASK-043 mb-11)')
    if co_runner_kind in MG_KINDS and not l2_observe:
        raise ValueError('a MemGuard run must carry the L2-refill observer (TASK-043 mb-11)')
    if (co_runner_kind in BURST_KINDS + ('mb1b_mg',)) != bool(burst_seed) or not 0 <= int(burst_seed) < 2 ** 64:
        raise ValueError('a 64-bit block seed is required for, and only for, the mb1b burst kinds (TASK-043 mb-9)')
    if co_runner_kind.endswith('q') != bool(quota_us and quota_period_us):
        raise ValueError('a CPU quota is required for, and only for, the quota co-runner kinds (TASK-041 mb-6)')
    if co_runner_kind.endswith('reg') != bool(reg_budget):
        raise ValueError('a regulator budget is required for, and only for, the mb1_bwreg co-runner (TASK-041)')
    if positive_control_pause_ms not in (0, 20) or (positive_control_pause_ms and
            (duration_s != 300 or co_runner_workers or placement != 'alone_iso' or co_runner_kind != 'mb1_cpu')):
        raise ValueError('PC3 requires the bounded 300s MB1 solo run with exactly 20 ms pulses')
    if px4_sched not in (None, 'other', 'rt'):
        raise ValueError('TASK-043: px4_sched is other or rt')
    rtmod = None
    if px4_sched is not None:  # TASK-043 mb-10 only: arm soft limit AND watchdog in every run; earlier designs unchanged
        import pi_rt as rtmod
    envmod = None
    if env_identity and rtmod is None:  # TASK-043 plan 41.64 (mb-11i): environment identity only, no arm or watchdog
        import pi_rt as envmod
    crmod = load_co_runner_module(co_runner_kind)
    reg_name = 'placements.json' if co_runner_kind == 'cr1' else placement_registry
    placement_cfg = crmod.load_placement(placement, Path(crmod.__file__).with_name(reg_name))
    if co_runner_kind == 'cr1':
        if not 0 <= co_runner_workers <= 16 or (co_runner_workers and placement == 'solo'):
            raise ValueError('co-runner workers 0..16 and a colocated placement (none/isolated) required')
        if placement == 'isolated' and not co_runner_workers:
            raise ValueError('isolated placement without a co-runner is not a defined configuration')
    elif not 0 <= co_runner_workers <= 3 or bool(co_runner_workers) != (placement != 'alone_iso'):
        raise ValueError('MB1 needs 1..3 threads (power-safety limit) with iso/shared placement, or 0 threads with alone_iso')
    binary, wrapper = prepare(build, run, config['binary_sha256'], params)
    records = []
    result = {'kind': 'bring_up_only', 'qualification': False,
              'pi_build_profile': profile, 'params_expected': params,
              'common_patch_set': config['common_patch_set'],
              'binary_sha256': config['binary_sha256'],
              'additional_candidate_patch': '0011-vehicle-imu-first-sample-bootstrap',
              'duration_s': duration_s,
              'startup_parity_params': STARTUP_PARITY_PARAMS,
              'ready': False, 'clean_exit': False, 'arming_attempted': False,
              'placement': placement, 'co_runner_workers': co_runner_workers,
              'px4_cpus_requested': placement_cfg['px4_cpus']}
    co_runner = None
    if co_runner_workers and co_runner_kind == 'cr1':
        # Same run supervisor, so one lifecycle owns both processes.
        co_runner = crmod.CoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner',
                                   co_runner_workers, duration_s + 60, placement)
    elif co_runner_workers and co_runner_kind == 'mb1_bwq':
        qmod = load_quota_module()
        co_runner = qmod.QuotaMbCoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner', co_runner_workers,
                                         duration_s + 60, placement, quota_us, quota_period_us, placement_registry)
    elif co_runner_workers and co_runner_kind in ('app_vidq', 'app_imgq'):
        qmod = load_quota_module()
        co_runner = qmod.QuotaAppCoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner', duration_s + 60,
                                          placement, co_runner_kind[4:7], quota_us, quota_period_us, placement_registry)
    elif co_runner_workers and co_runner_kind.startswith('app_'):
        regmod = load_regulator_module()
        app = co_runner_kind[4:7]
        if co_runner_kind.endswith('reg'):
            co_runner = regmod.RegulatedAppCoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner',
                                                    duration_s + 60, placement, app, reg_budget, placement_registry)
        else:
            co_runner = regmod.AppCoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner',
                                           duration_s + 60, placement, app, placement_registry)
    elif co_runner_workers and co_runner_kind in BURST_KINDS:
        # TASK-043 mb-9: mb1b (plain, under memreg, or under cpu.max), for duration_s + 60 s like every MB co-runner, so it
        # is still running when stop() verifies and removes a quota group after the 20-300 s window (plan 36.3, 37.1).
        co_runner = make_burst_co_runner(Path(crmod.__file__).resolve().parent, run / 'co_runner', co_runner_workers,
                                         duration_s + 60, placement, co_runner_kind, int(burst_seed), reg_budget,
                                         quota_us, quota_period_us, placement_registry)
    elif co_runner_workers and co_runner_kind in MG_KINDS:
        # TASK-043 mb-11: module loaded in start() (sentinel), limited right after GO, unloaded in every stop()
        co_runner = make_memguard_co_runner(Path(crmod.__file__).resolve().parent, run / 'co_runner', co_runner_workers,
                                            duration_s + 60, placement, co_runner_kind, int(burst_seed), mg_budget,
                                            placement_registry)
    elif co_runner_workers and co_runner_kind == 'mb1_bwreg':
        regmod = load_regulator_module()
        co_runner = regmod.RegulatedMbCoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner',
                                               co_runner_workers, duration_s + 60, placement, reg_budget,
                                               placement_registry)
    elif co_runner_workers:
        co_runner = crmod.MbCoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner',
                                     co_runner_workers, duration_s + 60, placement, co_runner_kind.split('_')[1],
                                     placement_registry)
    result['co_runner_kind'] = co_runner_kind
    result['perf_window'] = perf_window

    def command(module, *args, allow_nonzero=False):
        offset = (run / 'px4.log').stat().st_size
        completed = subprocess.run([str(binary.parent / ('px4-' + module)),
                                    '--instance', str(INSTANCE), *args],
                                   capture_output=True, text=True, timeout=4)
        output = command_output(completed.stdout, run / 'px4.log', offset)
        records.append({'module': module, 'args': args, 'returncode': completed.returncode,
                        'stdout': completed.stdout, 'stderr': completed.stderr,
                        'combined_output': output, 'daemon_log_offset': offset})
        (run / 'commands.json').write_text(json.dumps(records, indent=2))
        if completed.returncode and not allow_nonzero:
            raise RuntimeError(f'{module} command failed')
        return output

    process = None
    pulse = None
    pmu_probe = None
    observer = None
    def interrupted(signum, frame):
        raise RuntimeError(f'bounded runtime interrupted: {signum}')

    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)  # lost SSH control channel must still tear down owned processes
    signal.signal(signal.SIGALRM, interrupted)
    watchdog = None
    if envmod is not None:  # plan 41.64: before PX4 starts, as mb-10's env_before
        result['env_before'] = envmod.env_snapshot()
        result['env_before']['vcgencmd_sha256'] = tool_sha256('vcgencmd')  # plan 41.67 (amendment mb-11i-a1)
    if rtmod is not None:
        result['px4_sched_requested'] = px4_sched
        result['env_before'] = rtmod.env_snapshot()
        result['runner_rtprio_before'] = rtmod.rtprio_limit()
        # before PX4 starts: the soft limit is inherited by PX4 and its threads (OTHER 0 -> fallback; RT 99 -> SCHED_FIFO)
        result['rtprio_set'] = rtmod.set_rtprio_soft(99 if px4_sched == 'rt' else 0)
        result['rt_watchdog_build'] = rtmod.build_watchdog(Path(__file__).resolve().parent, run)
        watchdog = rtmod.Watchdog(result['rt_watchdog_build']['path'], duration_s, run / 'rtwd.jsonl')
        watchdog.wait_armed()  # armed BEFORE PX4 exists, so RT startup is covered
    with (run / 'px4.log').open('x') as log:
        try:
            signal.alarm(duration_s + 90)
            # Dynamic ELF + coreutils stdbuf: plain printf status lines flush
            # while running, rather than appearing only after daemon exit.
            # This observation adaptation is bring-up-only, not a primary run.
            process = subprocess.Popen([*crmod.px4_prefix(placement_cfg), 'stdbuf', '-oL', '-eL', str(binary), '-d', '-i', str(INSTANCE), '-w', str(run),
                                        '-s', str(wrapper), str(run)], stdout=log, stderr=log,
                                       start_new_session=True)
            print('STARTED', flush=True)  # host starts ticking while rcS boots
            if rtmod is not None:  # TASK-043: watch for starvation of CPUs 0-1 from PX4's exec to its exit
                exec_deadline = time.monotonic() + 3
                while time.monotonic() < exec_deadline:
                    try:
                        if Path(f'/proc/{process.pid}/comm').read_text().strip() == 'px4':
                            break
                    except OSError:
                        pass
                    time.sleep(0.01)
                else:
                    raise RuntimeError('PX4 did not exec within 3 s')
                watchdog.bind(process.pid, binary.resolve())
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError('PX4 exited during startup')
                if watchdog is not None and not watchdog.alive():
                    raise RuntimeError('TASK-043 starvation watchdog ended during PX4 startup')
                if (run / 'startup_complete').is_file():
                    break
                time.sleep(.1)
            else:
                raise RuntimeError('startup deadline exceeded')
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                if logger_ready(command('logger', 'status', allow_nonzero=True), run / 'storage/log'):
                    result['logger_ready'] = True
                    result['logger_storage_root'] = 'storage/log (relative to owned run cwd)'
                    break
                time.sleep(.1)
            else:
                raise RuntimeError('logger did not establish owned storage')
            command('mavlink', 'start', '-u', str(port), '-o', str(remote_port),
                    '-t', peer, '-m', 'custom', '-r', '1000000')
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                status = command('mavlink', 'status')
                if f'UDP ({port}' in status:
                    break
                time.sleep(.2)
            else:
                raise RuntimeError('MAVLink not ready')
            for name in ZEROED_STREAMS:
                command('mavlink', 'stream', '-u', str(port), '-s', name, '-r', '0')
            for spec in EVIDENCE_STREAMS:
                command('mavlink', 'stream', '-u', str(port), '-s', spec.name, '-r', str(spec.rate_hz))
            deadline = time.monotonic() + 5
            while True:
                streams = command('mavlink', 'status', 'streams')
                try:
                    verify_profile(streams)
                    break
                except Exception:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.1)
            for name, value in params.items():
                command('param', 'compare', name, str(value))
            if co_runner is not None:
                co_runner.start()  # allocated and self-tested, still idle
            result['px4_scheduling_before'] = crmod.sample_thread_scheduling(process.pid)
            if rtmod is not None:
                result['px4_threads_detail_before'] = rtmod.thread_detail(process.pid)
            pulse = None
            if positive_control_pause_ms:
                from positive_control import PulseController
                pulse = PulseController(process, binary, 0)
                pulse.preflight()  # aborts here, before READY, so a broken pulse path uses no measured attempt
            result['ready'] = True
            result['ready_monotonic_s'] = time.monotonic()  # TASK-043 plan 49.12: the host window starts here
            print('READY', flush=True)
            if co_runner is not None:
                co_runner.go()
                time.sleep(0.5)  # let PX4 finish spawning any late threads
                result['px4_scheduling_with_co_runner'] = crmod.sample_thread_scheduling(process.pid)
            elif co_runner_kind != 'cr1':  # C0: still prove where PX4 runs
                result['px4_scheduling_with_co_runner'] = crmod.sample_thread_scheduling(process.pid)
            if rtmod is not None:
                result['px4_threads_detail_with_co_runner'] = rtmod.thread_detail(process.pid)
            t_go = time.monotonic()
            result['t_go_monotonic_s'] = t_go  # TASK-043 plan 49.12 r3: the PMU probe and perf windows' GO
            if px4_pmu_probe:  # TASK-041 mechanism probe: PX4's own PMU counts on cores 0-1, once per second
                pmu_probe = start_px4_pmu_probe(Path(crmod.__file__).resolve().parent, run, duration_s + 30)
                result['px4_pmu'] = {'start_offset_s': time.monotonic() - t_go, 'argv': pmu_probe.args,
                                     'source_sha256': hashlib.sha256((Path(crmod.__file__).resolve().parent /
                                                                      'pmuprobe.c').read_bytes()).hexdigest(),
                                     'binary_sha256': hashlib.sha256((run / 'pmuprobe').read_bytes()).hexdigest(),
                                     'run_dir': str(run)}
            if l2_observe:  # TASK-043 mb-11: L2 refills on CPUs 2-3 (both counting domains) and per-second telemetry
                go_ref = co_runner.result['go_monotonic_s'] if co_runner is not None else t_go
                observer = load_memguard_module().Observer(Path(crmod.__file__).resolve().parent, run / 'l2obs',
                                                           duration_s + 30).start(go_ref)
            if positive_control_pause_ms:
                pulse.t_go = t_go
                pulse.start()
            perf_reset_done = False
            if co_runner_kind != 'cr1':  # platform evidence for every MB run, C0 included
                result['health_before'] = crmod.platform_health()
                result['cpu_stat_before'] = crmod.per_cpu_stat()
                result['freq_samples_khz'] = []
            deadline = time.monotonic() + duration_s + 30
            next_rt_scan = time.monotonic()
            while time.monotonic() < deadline:
                status = command('commander', 'status')
                if 'Disarmed' not in status:
                    raise RuntimeError('Disarmed state not confirmed')
                if select.select([0], [], [], 2)[0]:
                    if os.read(0, 128).strip() != b'STOP':
                        raise RuntimeError('control disconnect/unexpected command')
                    break
                if process.poll() is not None:
                    raise RuntimeError('PX4 exited unexpectedly')
                if watchdog is not None and not watchdog.alive():
                    raise RuntimeError('TASK-043 starvation watchdog ended during the run')
                if rtmod is not None and time.monotonic() >= next_rt_scan:  # TASK-043: CPU-2 exclusivity, every ~10 s
                    next_rt_scan = time.monotonic() + 10
                    own = {process.pid, watchdog.proc.pid}
                    bad = [t for t in rtmod.user_rt_tasks() if t['pid'] not in own]
                    result['user_rt_scans'] = result.get('user_rt_scans', 0) + 1
                    if bad:
                        result['user_rt_task_violations'] = bad
                        raise RuntimeError(f'TASK-043: foreign user-space RT task during the run: {bad[:3]}')
                if pulse is not None and pulse.error:
                    raise RuntimeError(f'PC3 pulse failure: {pulse.error}')
                if co_runner is not None and co_runner.proc.poll() is not None:
                    raise RuntimeError('co-runner exited during the run')
                if observer is not None and not observer.alive():
                    raise RuntimeError('TASK-043 L2-refill observer ended during the run')
                if getattr(co_runner, 'reg', None) is not None and co_runner.reg.poll() is not None:
                    raise RuntimeError('memreg regulator exited during the run')
                if co_runner is not None:
                    co_runner.sample_frequency()
                if co_runner_kind != 'cr1':
                    result['freq_samples_khz'].append(crmod.cpu_frequency_state()['cpu_freq_khz'])
                if perf_window and not perf_reset_done and time.monotonic() - t_go >= PERF_RESET_AFTER_GO_S:
                    # PX4's own per-task counters, restarted at the start of the frozen measurement window
                    command('perf', 'reset', allow_nonzero=True)
                    perf_reset_done = True
                    result['perf_reset_offset_s'] = time.monotonic() - t_go
            else:
                raise RuntimeError('host control deadline')
            if pulse is not None:
                result['positive_control'] = pulse.finish()
                pulse = None
                if result['positive_control']['error']:
                    raise RuntimeError('PC3 pulse failure: ' + result['positive_control']['error'])
            if perf_window:
                result['perf_dump_offset_s'] = time.monotonic() - t_go
                command('perf', allow_nonzero=True)
                result['perf_window_reset_done'] = perf_reset_done
            if co_runner_kind != 'cr1':
                result['health_after'] = crmod.platform_health()
                before = {int(k): tuple(v) for k, v in result['cpu_stat_before'].items()}
                result['cpu_busy_fraction_per_cpu'] = crmod.busy_fractions(before, crmod.per_cpu_stat())
            if pmu_probe is not None:
                result['px4_pmu']['returncode'] = stop_px4_pmu_probe(pmu_probe)
                pmu_probe = None
            if observer is not None:  # TASK-043 mb-11: stopped before the co-runner (and before MemGuard's unload)
                result['l2_observer'] = observer.stop()
                observer = None
            if co_runner is not None:  # stop the load first; its log is then complete and durable
                result['co_runner'] = co_runner.stop()
            for module in ('commander', 'work_queue', 'mavlink'):
                command(module, 'status')
            # Read-only publication/estimator evidence, not inferred from a
            # configured stream or from successful actuator reception.
            for module, *args in DIAGNOSTIC_COMMANDS:
                command(module, *args, allow_nonzero=True)
            for name in params:
                command('param', 'show', name)
        except Exception as error:
            result['error'] = str(error)
        finally:
            signal.alarm(0)
            if pmu_probe is not None:
                try:  # TASK-043 mb-11 review r1: no cleanup failure may skip the co-runner's (MemGuard's) teardown
                    result.setdefault('px4_pmu', {})['returncode'] = stop_px4_pmu_probe(pmu_probe)
                except Exception as error:
                    result['teardown_error'] = f'pmu probe stop: {error}'
            if pulse is not None:
                result['positive_control'] = pulse.finish()
                if result['positive_control']['error']:
                    result['error'] = result.get('error') or ('PC3 pulse failure: ' + result['positive_control']['error'])
            if observer is not None:
                try:
                    result['l2_observer'] = observer.stop()
                except Exception as error:
                    result['teardown_error'] = f'observer stop: {error}'
            try:
                if co_runner is not None and co_runner.proc is not None and 'stopped' not in co_runner.result:
                    result['co_runner'] = co_runner.stop()
            except Exception as error:
                result['teardown_error'] = f'co-runner stop: {error}'
            finally:
                if co_runner is not None and 'memguard' in co_runner.result and \
                        not co_runner.result['memguard'].get('teardown_done'):
                    co_runner._mg_teardown()  # TASK-043 mb-11: never leave the module loaded, whatever failed above
                    result['co_runner'] = co_runner.result
            # Results survive even a broken teardown, unlike the historic A/B bug.
            (run / 'result.json').write_text(json.dumps(result, indent=2))
            if process is not None and process.poll() is None:
                try:
                    # The server may close IPC before this client receives its
                    # acknowledgement. Exit status + exit log prove teardown,
                    # never the client's return code alone.
                    command('shutdown', allow_nonzero=True)
                    process.wait(timeout=10)
                except Exception as error:
                    result['teardown_error'] = str(error)
                    os.killpg(process.pid, 2)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, 9)
                        process.wait(timeout=5)
            if process is not None:
                # A diagnostic debugger/launcher can exit before a forked
                # startup client. Its new session/group is exclusively ours.
                if terminate_owned_residue(process.pid):
                    result['teardown_error'] = 'owned process group survived launcher exit'
            result['clean_exit'] = (process is not None and teardown_confirmed(
                process.returncode, (run / 'px4.log').read_text(), 'teardown_error' in result))
            if watchdog is not None:  # PX4 has exited, so the watchdog ends with reason px4_exited (or recorded a stall)
                result['rt_watchdog'] = watchdog.finish()
                recs = result['rt_watchdog']['records']
                if result['rt_watchdog']['returncode'] != 0 or not recs or recs[-1].get('reason') != 'px4_exited':
                    result['error'] = result.get('error') or 'TASK-043 starvation watchdog did not end cleanly'
            if rtmod is not None:
                result['env_after'] = rtmod.env_snapshot()
            if envmod is not None:  # plan 41.64: after teardown, as mb-10's env_after
                result['env_after'] = envmod.env_snapshot()
                result['env_after']['vcgencmd_sha256'] = tool_sha256('vcgencmd')  # plan 41.67 (amendment mb-11i-a1)
            (run / 'result.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    co_ok = co_runner is None or bool(result.get('co_runner', {}).get('clean_exit'))
    return 0 if result['ready'] and result['clean_exit'] and 'error' not in result and co_ok else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--peer', required=True)
    parser.add_argument('--port', type=int, default=14561)
    parser.add_argument('--remote-port', type=int, default=14560)
    parser.add_argument('--duration', type=int, choices=(60, 300), default=60)
    parser.add_argument('--profile', choices=('W1', 'W0'), default='W1')
    parser.add_argument('--co-runner-workers', type=int, default=0)
    parser.add_argument('--placement', default='none', help='CR1: none|isolated; MB1: a placement id of the registry')
    parser.add_argument('--placement-registry', default='mb_placements.json', help='MB1 placement registry file staged beside this script')
    parser.add_argument('--co-runner-kind', choices=('cr1', 'mb1_bw', 'mb1_cpu', 'mb1_bwreg', 'app_vid', 'app_img',
                                                     'app_vidreg', 'app_imgreg', 'mb1_bwq', 'app_vidq', 'app_imgq')
                        + BURST_KINDS + MG_KINDS,
                        default='cr1')
    parser.add_argument('--quota-us', type=int, default=0, help='TASK-041 cgroup cpu.max quota (quota designs mb-6 to mb-8; quota kinds only)')
    parser.add_argument('--quota-period-us', type=int, default=0, help='TASK-041 cgroup cpu.max period (quota designs mb-6 to mb-8)')
    parser.add_argument('--reg-budget', type=int, default=0, help='TASK-041 memreg budget (regulated kinds only)')
    parser.add_argument('--px4-pmu-probe', action='store_true', help='TASK-041: record PX4 cores 0-1 PMU counts')
    parser.add_argument('--perf-window', action='store_true')
    parser.add_argument('--positive-control-pause-ms', type=int, choices=(0, 20), default=0)
    parser.add_argument('--burst-seed', type=int, default=0, help='TASK-043 mb-9: the block seed of the mb1b kinds')
    parser.add_argument('--px4-sched', choices=('other', 'rt'), default=None,
                        help='TASK-043 mb-10: PX4 scheduling arm (implies the soft RLIMIT_RTPRIO and the starvation watchdog)')
    parser.add_argument('--mg-budget', type=int, default=0, help='TASK-043 mb-11: MemGuard budget (MemGuard kinds only)')
    parser.add_argument('--l2-observe', action='store_true', help='TASK-043 mb-11: L2-refill observer and telemetry')
    parser.add_argument('--env-identity', action='store_true',
                        help='TASK-043 plan 41.64: environment identity before and after the run (pi_rt.env_snapshot)')
    args = parser.parse_args()
    return execute(args.build, args.run, args.peer, args.port, args.remote_port, args.duration, args.profile,
                   args.co_runner_workers, args.placement, args.co_runner_kind, args.perf_window, args.placement_registry,
                   args.positive_control_pause_ms, args.reg_budget, args.px4_pmu_probe,
                   args.quota_us, args.quota_period_us, args.px4_sched, args.burst_seed, args.mg_budget,
                   args.l2_observe, args.env_identity)


if __name__ == '__main__':
    raise SystemExit(main())
