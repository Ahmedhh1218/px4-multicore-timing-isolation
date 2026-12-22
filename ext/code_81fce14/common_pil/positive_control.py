"""TASK-034 PC3: bounded, auditable pause of the supervisor's own PX4 process.

Only the mb-4 pilot uses this. A process identity mismatch or signal error is
fatal; a finally block always attempts SIGCONT, including during teardown.
"""
import os
from pathlib import Path
import signal
import threading
import time

FIRST_S = 25
LAST_S = 294
PERIOD_S = 1
PAUSE_S = 0.020
MIN_VERIFIED = 250


def verify_record(record):
    """Return true only for a complete, well-timed in-window PC3 pulse record."""
    if not isinstance(record, dict) or record.get('kind') != 'owned_px4_sigstop_20ms' \
            or record.get('error') or record.get('resumed') is not True:
        return False
    pulses = record.get('pulses')
    if not isinstance(pulses, list) or len(pulses) < MIN_VERIFIED or len(pulses) > LAST_S-FIRST_S+1:
        return False
    slots = set()
    for p in pulses:
        if not isinstance(p, dict) or set(p) != {'slot_s', 'start_s', 'end_s', 'exe_verified', 'stopped_verified'}:
            return False
        slot, start, end = p['slot_s'], p['start_s'], p['end_s']
        if (type(slot) is not int or slot < FIRST_S or slot > LAST_S or slot in slots
                or p['exe_verified'] is not True or p['stopped_verified'] is not True):
            return False
        if not all(type(v) in (int, float) and 0 <= v < 300 for v in (start, end)):
            return False
        if not (slot - 0.1 <= start <= slot + 0.5 and 0.010 <= end-start <= 0.100):
            return False
        slots.add(slot)
    return True


def _process_state(pid):
    for line in Path(f'/proc/{pid}/status').read_text().splitlines():
        if line.startswith('State:'):
            return line.split()[1]
    raise RuntimeError('PX4 process State is absent')


class PulseController:
    def __init__(self, process, binary, t_go, *, clock=time.monotonic, kill=os.kill, exe_read=None,
                 state_read=_process_state, sleep=time.sleep):
        self.process = process
        self.binary = Path(binary).resolve()
        self.t_go = t_go
        self.clock = clock
        self.kill = kill
        self.exe_read = exe_read or (lambda pid: Path(f'/proc/{pid}/exe').resolve())
        self.state_read = state_read
        self.sleep = sleep
        self.stop_event = threading.Event()
        self.pulses = []
        self.error = None
        self.resumed = True
        self.thread = threading.Thread(target=self._run, name='task034-pc3-pulse', daemon=True)

    def preflight(self):
        """Fail before the measured run starts (pre-measurement, no attempt budget) if the pulse path cannot work here."""
        if self.process.poll() is not None or self.exe_read(self.process.pid) != self.binary:
            raise RuntimeError('PC3 preflight: PX4 process identity/liveness check failed')
        if self.state_read(self.process.pid) == 'T':
            raise RuntimeError('PC3 preflight: PX4 is already stopped')

    def start(self):
        self.thread.start()

    def _run(self):
        try:
            for slot in range(FIRST_S, LAST_S + 1, PERIOD_S):
                wait = self.t_go + slot - self.clock()
                if self.stop_event.wait(max(0, wait)):
                    return
                if self.process.poll() is not None or self.exe_read(self.process.pid) != self.binary:
                    raise RuntimeError('PC3 PX4 process identity/liveness changed')
                stopped = False
                try:
                    self.kill(self.process.pid, signal.SIGSTOP)
                    stopped = True
                    limit = self.clock() + 0.1
                    while self.state_read(self.process.pid) != 'T':
                        if self.clock() >= limit:
                            raise RuntimeError('PX4 did not enter stopped state within 100 ms')
                        self.sleep(.001)
                    start = self.clock() - self.t_go
                    self.stop_event.wait(PAUSE_S)
                finally:
                    if stopped:
                        try:
                            self.kill(self.process.pid, signal.SIGCONT)
                        except OSError:
                            self.resumed = False
                            raise
                end = self.clock() - self.t_go
                self.pulses.append({'slot_s': slot, 'start_s': start, 'end_s': end,
                                    'exe_verified': True, 'stopped_verified': True})
                if self.stop_event.is_set():
                    return
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'

    def finish(self):
        self.stop_event.set()
        if self.thread.ident is not None:  # a controller whose preflight failed was never started
            self.thread.join(timeout=2)
        if self.thread.is_alive():
            self.error = 'PC3 pulse thread did not terminate'
        # Idempotent rescue even if the thread failed mid-pulse. Never let a
        # teardown leave the target stopped without surfacing failure.
        if self.process.poll() is None:
            try:
                self.kill(self.process.pid, signal.SIGCONT)
            except OSError as exc:
                self.resumed = False
                self.error = f'SIGCONT rescue failed: {exc}'
        return {'kind': 'owned_px4_sigstop_20ms', 'pulses': list(self.pulses),
                'resumed': self.resumed, 'error': self.error}
