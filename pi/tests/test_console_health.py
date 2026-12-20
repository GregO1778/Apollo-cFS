import unittest,threading,json,urllib.request
from http.server import ThreadingHTTPServer
from cfs_browser import handler
from unittest.mock import Mock
from unittest.mock import patch
import cfs_console_service as service

class HealthTests(unittest.TestCase):
 def state(self):
  return dict(session_id='owned',connected=True,closed=False,fault=None,busy=False,
    computers={name:dict(fault=0) for name in ('LM','CM','AGS','LVDC')})
 def test_health_endpoint_does_not_refresh_or_acquire_operation(self):
  controller=Mock();controller.snapshot.return_value=self.state()
  server=ThreadingHTTPServer(('127.0.0.1',0),handler(controller))
  worker=threading.Thread(target=server.serve_forever);worker.start()
  try:
   with urllib.request.urlopen(f'http://127.0.0.1:{server.server_port}/api/health',timeout=3) as response:
    self.assertEqual(json.load(response)['session_id'],'owned')
   controller.snapshot.assert_called_once();controller.refresh.assert_not_called()
  finally:server.shutdown();server.server_close();worker.join(timeout=3)
 def test_three_failures_stop_monitoring(self):
  health=service.ConsoleHealth('owned')
  with patch.object(service,'request',side_effect=TimeoutError('no response')):
   health.check('url');health.check('url')
   with self.assertRaisesRegex(RuntimeError,'three consecutive'):health.check('url')
  self.assertEqual(health.snapshot()['consecutive_failures'],3)
 def test_success_resets_consecutive_failure_count(self):
  health=service.ConsoleHealth('owned')
  with patch.object(service,'request',side_effect=[OSError('temporary'),self.state(),OSError('again')]):
   for _ in range(3):health.check('url')
  self.assertEqual(health.failures,1)
 def test_busy_execution_is_healthy(self):
  state=self.state();state.update(busy=True,all_computers_paused=False,telemetry_age_seconds=100)
  with patch.object(service,'request',return_value=state):service.ConsoleHealth('owned').check('url')
 def test_wrong_endpoint_or_fleet_is_rejected(self):
  for changes in (dict(session_id='other'),dict(computers={}),dict(connected=False),dict(closed=True),dict(fault='bridge timeout')):
   with patch.object(service,'request',return_value={**self.state(),**changes}):
    with self.assertRaises(RuntimeError):service.ConsoleHealth('owned').check('url')
 def test_faulted_computer_is_rejected(self):
  state=self.state();state['computers']['AGS']['fault']=1
  with patch.object(service,'request',return_value=state):
   with self.assertRaisesRegex(RuntimeError,'AGS'):service.ConsoleHealth('owned').check('url')
 def test_error_evidence_is_bounded(self):
  health=service.ConsoleHealth('owned')
  with patch.object(service,'request',side_effect=ValueError('x'*5000)):health.check('url')
  self.assertEqual(len(health.last_error),500)

 def test_verified_pause_quarantine_can_remain_available_for_recovery(self):
  state=self.state();state.update(fault='lost input',recovery={'required':True},all_computers_paused=True)
  health=service.ConsoleHealth('owned')
  with patch.object(service,'request',return_value=state):health.check('url')
  self.assertTrue(health.snapshot()['quarantined'])
 def test_uncertain_pause_still_stops_supervised_runtime(self):
  state=self.state();state.update(fault='lost input',recovery={'required':True},all_computers_paused=False)
  with patch.object(service,'request',return_value=state):
   with self.assertRaises(RuntimeError):service.ConsoleHealth('owned').check('url')
 def test_reload_changes_flight_session_not_controller_identity(self):
  state=self.state();state.update(controller_id='owned',session_id='new-flight')
  with patch.object(service,'request',return_value=state):service.ConsoleHealth('owned').check('url')

if __name__=='__main__':unittest.main()
