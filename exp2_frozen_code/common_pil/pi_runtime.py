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


def profile_config(name, path=PROFILE_PATH):
    profiles = json.loads(path.read_text())
    if profiles.get('profile_version') != 'task028-pi-profiles-1':
        raise ValueError('unsupported Pi build-profile registry')
    try:
        config = profiles['profiles'][name]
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


def load_co_runner_module():
    # Staged flat on the Pi (pi_corunner.py beside this file); a package on the host.
    try:
        from common_pil.co_runner import pi_corunner
    except ImportError:
        import pi_corunner
    return pi_corunner


def execute(build, run, peer, port, remote_port, duration_s=60, profile='W1',
            co_runner_workers=0, placement='none'):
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
    crmod = load_co_runner_module()
    placement_cfg = crmod.load_placement(placement, Path(crmod.__file__).with_name('placements.json'))
    if not 0 <= co_runner_workers <= 16 or (co_runner_workers and placement == 'solo'):
        raise ValueError('co-runner workers 0..16 and a colocated placement (none/isolated) required')
    if placement == 'isolated' and not co_runner_workers:
        raise ValueError('isolated placement without a co-runner is not a defined configuration')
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
    if co_runner_workers:
        # Same run supervisor, so one lifecycle owns both processes.
        co_runner = crmod.CoRunner(Path(crmod.__file__).resolve().parent, run / 'co_runner',
                                   co_runner_workers, duration_s + 60, placement)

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
    def interrupted(signum, frame):
        raise RuntimeError(f'bounded runtime interrupted: {signum}')

    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)  # lost SSH control channel must still tear down owned processes
    signal.signal(signal.SIGALRM, interrupted)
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
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError('PX4 exited during startup')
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
            result['ready'] = True
            print('READY', flush=True)
            if co_runner is not None:
                co_runner.go()
                time.sleep(0.5)  # let PX4 finish spawning any late threads
                result['px4_scheduling_with_co_runner'] = crmod.sample_thread_scheduling(process.pid)
            deadline = time.monotonic() + duration_s + 30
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
                if co_runner is not None and co_runner.proc.poll() is not None:
                    raise RuntimeError('co-runner exited during the run')
                if co_runner is not None:
                    co_runner.sample_frequency()
            else:
                raise RuntimeError('host control deadline')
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
            if co_runner is not None and co_runner.proc is not None and 'stopped' not in co_runner.result:
                result['co_runner'] = co_runner.stop()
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
    parser.add_argument('--placement', choices=('none', 'isolated'), default='none')
    args = parser.parse_args()
    return execute(args.build, args.run, args.peer, args.port, args.remote_port, args.duration, args.profile,
                   args.co_runner_workers, args.placement)


if __name__ == '__main__':
    raise SystemExit(main())
