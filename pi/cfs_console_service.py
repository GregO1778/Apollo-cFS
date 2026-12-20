"""Supervise a fresh original-engine console in a private Linux IPC namespace.

Run in the foreground. SIGTERM/Control-C stop both owned children. This mode
does not preserve cFS reset memory across service restarts.
"""
import argparse
import json
import signal
import socket
import subprocess
import sys
import time
import urllib.request
import uuid
from pathlib import Path

from isolated_cfs import DiagnosticIsolation


def stop_children(children):
    """Attempt every child even if another fails; never signal stored PIDs."""
    errors = []
    for child in reversed(children):
        try:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=10)
            if child.poll() is None:
                raise RuntimeError('Child did not exit')
        except Exception as error:
            errors.append(f'{child.pid}: {error}')
    if errors:
        raise RuntimeError('Incomplete console shutdown: ' + '; '.join(errors))


def validate_connection(result):
    state = result.get('state', {})
    computers = state.get('computers', {})
    if (result.get('ok') is not True or not state.get('all_computers_paused')
            or len(computers) != 4 or any(c.get('cycles') != 0 for c in computers.values())):
        raise RuntimeError('Fresh console must connect four paused computers at zero cycles')
    return state


def request(url, payload=None):
    req = urllib.request.Request(url, data=None if payload is None else json.dumps(payload).encode(),
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=5) as response:
        return json.load(response)


class ConsoleHealth:
    """Bound transport failures; never mistake busy operations for failed flight."""
    def __init__(self, session_id):
        self.session_id = session_id
        self.failures = 0
        self.last_error = None
        self.checks = 0
        self.quarantined = False

    def check(self, url):
        self.checks += 1
        try:
            state = request(url + '/api/health')
        except (OSError, ValueError) as error:
            self.failures += 1
            self.last_error = str(error)[:500]
            if self.failures >= 3:
                raise RuntimeError('Console health failed after three consecutive requests: ' + self.last_error) from error
            return
        if not isinstance(state, dict) or state.get('controller_id',state.get('session_id')) != self.session_id:
            raise RuntimeError('Console health response has a different session identity')
        self.quarantined = bool(state.get('fault') and (state.get('recovery') or {}).get('required') and state.get('all_computers_paused'))
        if (state.get('fault') and not self.quarantined) or state.get('closed') or not state.get('connected'):
            raise RuntimeError('Console controller unhealthy: ' + str(state.get('fault') or 'closed or disconnected')[:500])
        if set(state.get('computers', {})) != {'LM', 'CM', 'AGS', 'LVDC'}:
            raise RuntimeError('Console health response is missing a required computer')
        for name, computer in state['computers'].items():
            if not isinstance(computer, dict) or (computer.get('fault') != 0 and not self.quarantined):
                raise RuntimeError('Console computer unhealthy: ' + name)
        self.failures = 0
        self.last_error = None

    def snapshot(self):
        return dict(quarantined=self.quarantined, checks=self.checks, consecutive_failures=self.failures, last_error=self.last_error)


def check_ports(port):
    for kind, number in ((socket.SOCK_DGRAM, 8052), (socket.SOCK_DGRAM, 5013),
                         (socket.SOCK_STREAM, port)):
        with socket.socket(socket.AF_INET, kind) as probe:
            if kind == socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind(('127.0.0.1', number))


def supervise(runtime, output, port=8095):
    runtime = Path(runtime).resolve()
    if not (runtime / 'core-cpu1').is_file():
        raise ValueError('Expected installed cpu1 runtime containing core-cpu1')
    if not 1 <= port <= 65535:
        raise ValueError('Invalid browser port')
    isolation = DiagnosticIsolation()  # Fail closed before starting anything.
    check_ports(port)
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)  # Never overwrite another run.
    children = []
    stopping = False
    status = {'status': 'starting', 'reset_memory_persists_after_exit': False}
    def save():
        temporary = output / 'status.tmp'
        temporary.write_text(json.dumps(status, indent=2) + '\n', encoding='utf-8')
        temporary.replace(output / 'status.json')
    def stop_signal(*_):
        nonlocal stopping
        stopping = True
    previous = {s: signal.signal(s, stop_signal) for s in (signal.SIGINT, signal.SIGTERM)}
    save()
    try:
        with (output / 'core.log').open('w') as core_log, (output / 'browser.log').open('w') as browser_log:
            core = isolation.start(runtime, core_log)
            children.append(core)
            deadline = time.monotonic() + 30
            while 'OPERATIONAL' not in (output / 'core.log').read_text(errors='replace'):
                if stopping:
                    return
                if core.poll() is not None:
                    raise RuntimeError('cFS exited during startup; see core.log')
                if time.monotonic() >= deadline:
                    raise TimeoutError('cFS startup exceeded 30 seconds')
                time.sleep(.1)
            status['isolation'] = isolation.evidence(core)
            browser = subprocess.Popen([sys.executable, str(Path(__file__).with_name('cfs_browser.py')),
                                        '--port', str(port), '--runtime', str(runtime), '--ready-file', str(output / 'browser-ready.json')], stdin=subprocess.DEVNULL,
                                       stdout=browser_log, stderr=subprocess.STDOUT)
            children.append(browser)
            url = f'http://127.0.0.1:{port}'
            deadline = time.monotonic() + 20
            while True:
                if stopping:
                    return
                if any(c.poll() is not None for c in children):
                    raise RuntimeError('Console child exited during startup')
                try:
                    ready = json.loads((output / 'browser-ready.json').read_text(encoding='utf-8'))
                    state = request(url + '/api/state')
                    if state.get('session_id') != ready['session_id']:
                        raise RuntimeError('HTTP endpoint does not belong to the launched browser')
                    break
                except OSError:
                    if time.monotonic() >= deadline:
                        raise TimeoutError('Browser startup exceeded 20 seconds')
                    time.sleep(.1)
            state = validate_connection(request(url + '/api/command', dict(command='connect',
                session_id=state['session_id'], revision=state['revision'], request_id=str(uuid.uuid4()))))
            status.update(status='ready', url=url, core_pid=core.pid, browser_pid=browser.pid)
            save()
            print(f'Four original computers connected and paused: {url}', flush=True)
            health = ConsoleHealth(state['session_id'])
            next_health = time.monotonic()
            while not stopping:
                if any(c.poll() is not None for c in children):
                    raise RuntimeError('Console child exited; stopping its companion')
                if time.monotonic() >= next_health:
                    try:
                        health.check(url)
                    finally:
                        status['health'] = health.snapshot()
                        save()
                    next_health = time.monotonic() + 1
                time.sleep(.2)
    except BaseException as error:
        status.update(status='failed', error=str(error))
        # Preserve the failed controller's record before companion cleanup removes
        # its HTTP endpoint. Never accept a different console's journal.
        if status.get('url') is not None:
            try:
                record = request(url + '/api/trace.json')
                if record.get('state', {}).get('controller_id',record.get('state', {}).get('session_id')) != state.get('controller_id',state['session_id']):
                    raise RuntimeError('Failure record belongs to another console')
                (output / 'failure-record.json').write_text(json.dumps(record, indent=2)+'\n', encoding='utf-8')
                status['failure_record_saved'] = True
            except Exception as record_error:
                status['failure_record_saved'] = False
                status['failure_record_error'] = str(record_error)
        raise
    finally:
        try:
            stop_children(children)
            if status['status'] != 'failed':
                status['status'] = 'stopped'
        except Exception as error:
            status.update(status='cleanup_failed', cleanup_error=str(error))
            raise
        finally:
            save()
            for sig, handler in previous.items():
                signal.signal(sig, handler)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path, help='New directory for logs/status')
    parser.add_argument('--port', type=int, default=8095)
    args = parser.parse_args()
    supervise(args.runtime, args.output, args.port)
