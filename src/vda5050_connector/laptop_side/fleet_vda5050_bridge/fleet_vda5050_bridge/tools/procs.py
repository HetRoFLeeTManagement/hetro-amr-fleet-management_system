"""Process handling shared by the e2e test runners.

Children run in their own process group (so one SIGINT stops a `ros2 run` wrapper AND its python child).
Because of that they do NOT get the terminal's Ctrl+C - so ProcessGroup stops them itself on normal exit,
on an exception, on Ctrl+C (SIGINT) and on SIGTERM. Nothing may be left running after a test.
"""

import os
import signal
import socket
import subprocess
import time

PKG = 'fleet_vda5050_bridge'
BRIDGE_PROGRAMS = ('talker', 'listener', 'mock_agv', 'mock_rmf', 'mqtt_monitor')
ROBOT_PROGRAMS = ('robot', 'fake_stack')


def bridge_processes(programs=BRIDGE_PROGRAMS):
    """pids of bridge programs already running. Matches the program path argument exactly, NOT the whole
    command line (a shell whose command merely mentions a name must not match - pgrep -f trap)."""
    ends = tuple(f'/{PKG}/{p}' for p in programs)
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            args = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
        except OSError:
            continue
        if any(a.decode(errors='replace').endswith(ends) for a in args[:2]):
            found.append(pid)
    return found


def preflight(programs=BRIDGE_PROGRAMS, broker=('localhost', 1883)):
    """None if OK, else the reason the test must not start."""
    if os.environ.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp' or \
            'localhost' not in os.environ.get('CYCLONEDDS_URI', ''):
        return 'Source vda5050_connector/dds/env_localhost.sh first (CycloneDDS on 127.0.0.1).'
    try:
        socket.create_connection(broker, 2).close()
    except OSError:
        return f'No MQTT broker on {broker[0]}:{broker[1]} (sudo systemctl start mosquitto).'
    others = bridge_processes(programs)
    if others:
        return (f'Bridge processes already running (pids {" ".join(others)}) - they would answer the same MQTT '
                f'topics and spoil the test. Stop them first.')
    return None


def wait_for_line(path, text, timeout):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if os.path.exists(path) and text in open(path, errors='replace').read():
            return True
        time.sleep(0.2)
    return False


class ProcessGroup:
    def __init__(self):
        self.procs = []                      # (name, Popen, file)
        self._old = {}

    def __enter__(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self._old[sig] = signal.signal(sig, self._on_signal)
        return self

    def __exit__(self, *_exc):
        self.stop_all()
        for sig, h in self._old.items():
            signal.signal(sig, h)
        return False

    def _on_signal(self, signum, _frame):
        raise KeyboardInterrupt(f'signal {signum}')

    def start(self, name, cmd, log_path, env=None):
        f = open(log_path, 'w')
        full_env = None if env is None else {**os.environ, **env}
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True, env=full_env)
        self.procs.append((name, p, f))
        return p

    def stop(self, name, timeout=8.0):
        for i, (n, p, f) in enumerate(self.procs):
            if n == name:
                _stop(p, n, timeout)
                f.close()
                del self.procs[i]
                return

    def kill_hard(self, name):
        """SIGKILL (no goodbye) - to test Last Will / link loss."""
        for n, p, _f in self.procs:
            if n == name and p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()

    def stop_all(self):
        while self.procs:
            n, p, f = self.procs.pop()       # reverse start order
            _stop(p, n)
            f.close()
            time.sleep(0.3)


def _stop(p, name, timeout=8.0):
    if p.poll() is not None:
        return p.returncode
    try:
        os.killpg(p.pid, signal.SIGINT)
        return p.wait(timeout)
    except subprocess.TimeoutExpired:
        print(f'  {name} did not stop on SIGINT - killing')
        os.killpg(p.pid, signal.SIGKILL)
        return p.wait()
    except ProcessLookupError:
        return p.wait()
