import subprocess
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
import cfs_console_service as service


class ConsoleServiceTests(unittest.TestCase):
    def child(self):
        child = Mock(pid=123)
        child.poll.side_effect = [None, 0]
        return child

    def test_stop_escalates_after_timeout(self):
        child = self.child()
        child.wait.side_effect = [subprocess.TimeoutExpired('core', 10), 0]
        service.stop_children([child])
        child.terminate.assert_called_once()
        child.kill.assert_called_once()
        self.assertEqual(child.wait.call_count, 2)

    def test_one_cleanup_failure_does_not_abandon_other_child(self):
        core, browser = self.child(), self.child()
        browser.terminate.side_effect = OSError('denied')
        with self.assertRaisesRegex(RuntimeError, 'Incomplete console shutdown'):
            service.stop_children([core, browser])
        core.terminate.assert_called_once()
        core.wait.assert_called_once()

    def test_exited_child_is_not_signalled(self):
        child = Mock()
        child.poll.return_value = 1
        service.stop_children([child])
        child.terminate.assert_not_called()

    def test_connection_rejects_running_missing_or_nonzero_computers(self):
        state = dict(all_computers_paused=True, computers={str(i): {'cycles': 0} for i in range(4)})
        self.assertIs(service.validate_connection(dict(ok=True, state=state)), state)
        for bad in ({**state, 'all_computers_paused': False},
                    {**state, 'computers': {}},
                    {**state, 'computers': {str(i): {'cycles': 1} for i in range(4)}}):
            with self.assertRaises(RuntimeError):
                service.validate_connection(dict(ok=True, state=bad))

    def test_occupied_port_is_rejected(self):
        with patch.object(service.socket, 'socket') as socket:
            socket.return_value.__enter__.return_value.bind.side_effect = OSError('occupied')
            with self.assertRaises(OSError):service.check_ports(8095)

    def test_http_probe_allows_time_wait_reuse(self):
        with patch.object(service.socket, 'socket') as factory:
            service.check_ports(8095)
            factory.return_value.__enter__.return_value.setsockopt.assert_called_once_with(
                service.socket.SOL_SOCKET, service.socket.SO_REUSEADDR, 1)

    def test_unsupported_isolation_starts_nothing(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime = Path(folder)
            (runtime / 'core-cpu1').touch()
            with patch.object(service, 'DiagnosticIsolation', side_effect=RuntimeError('denied')), patch.object(service.subprocess, 'Popen') as start:
                with self.assertRaisesRegex(RuntimeError, 'denied'):
                    service.supervise(runtime, runtime / 'logs')
                start.assert_not_called()
                self.assertFalse((runtime / 'logs').exists())

    def test_core_start_failure_is_recorded(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime = Path(folder)
            (runtime / 'core-cpu1').touch()
            with patch.object(service, 'DiagnosticIsolation') as isolation, patch.object(service, 'check_ports'):
                isolation.return_value.start.side_effect = OSError('launch failed')
                with self.assertRaisesRegex(OSError, 'launch failed'):
                    service.supervise(runtime, runtime / 'logs')
            self.assertIn('launch failed', (runtime / 'logs/status.json').read_text())

    def test_endpoint_identity_mismatch_stops_both_children_without_connect(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime = Path(folder)
            (runtime / 'core-cpu1').touch()
            output = runtime / 'logs'
            core, browser = Mock(pid=1), Mock(pid=2)
            core.poll.return_value = browser.poll.return_value = None
            def start_core(*args):
                (output / 'core.log').write_text('OPERATIONAL')
                return core
            def start_browser(*args, **kwargs):
                (output / 'browser-ready.json').write_text(json.dumps({'session_id': 'owned'}))
                return browser
            with patch.object(service, 'DiagnosticIsolation') as isolation, patch.object(service, 'check_ports'), patch.object(service.subprocess, 'Popen', side_effect=start_browser), patch.object(service, 'request', return_value={'session_id': 'other'}) as request, patch.object(service, 'stop_children') as stop:
                isolation.return_value.start.side_effect = start_core
                isolation.return_value.evidence.return_value = {}
                with self.assertRaisesRegex(RuntimeError, 'does not belong'):
                    service.supervise(runtime, output)
                request.assert_called_once_with('http://127.0.0.1:8095/api/state')
                stop.assert_called_once_with([core, browser])
                self.assertEqual(json.loads((output / 'status.json').read_text())['status'], 'failed')


if __name__ == '__main__':unittest.main()
