import copy,json,tempfile,unittest,uuid
from pathlib import Path
from cfs_live import LiveCfs
from test_cfs_live import FakeBridge

class RecoveryTests(unittest.TestCase):
 def setUp(self):
  self.directory=tempfile.TemporaryDirectory();self.bridge=FakeBridge()
  self.console=LiveCfs(lambda:self.bridge,recording_directory=self.directory.name)
  self.call('connect')
 def tearDown(self):
  self.bridge.hook=None;self.bridge.fail_pause=False
  self.console.close();self.directory.cleanup()
 def request(self,name,**kw):
  return dict(command=name,request_id=str(uuid.uuid4()),session_id=self.console.session_id,revision=self.console.revision,**kw)
 def call(self,name,**kw):return self.console.command(self.request(name,**kw))
 def fail_after(self,target='CM',action='step'):
  def hook(n,a):
   if n==target and a==action:raise TimeoutError('injected lost confirmation')
  self.bridge.hook=hook
 def test_partial_step_preserves_complete_state_and_durable_incident(self):
  self.call('vehicle',configuration={});before=self.console.snapshot()
  self.fail_after();r=self.call('step',seconds=.02)
  self.assertFalse(r['ok']);s=r['state'];incident=s['recovery']
  self.assertEqual(s['sequence'],0);self.assertEqual(s['vehicle'],before['vehicle'])
  self.assertEqual(incident['observed_before_pause']['LM']['step_sequence'],1)
  self.assertEqual(incident['observed_before_pause']['AGS']['step_sequence'],0)
  self.assertEqual(incident['last_confirmed_state']['computers']['LM']['step_sequence'],0)
  self.assertTrue(incident['pause_confirmed']);self.assertFalse(incident['continuation_supported'])
  saved=json.loads(next(Path(self.directory.name).glob('recovery-*.json')).read_text())
  self.assertEqual(saved['recovery'],incident)
  self.assertFalse(saved['restorable_checkpoint'])
 def test_consistent_hardware_barrier_still_cannot_reconnect_after_lost_ack(self):
  self.call('vehicle',configuration={});self.fail_after('LVDC')
  r=self.call('step',seconds=.02);self.assertFalse(r['ok'])
  self.assertEqual({s['step_sequence'] for s in self.bridge.states.values()},{1})
  self.bridge.hook=None;self.assertTrue(self.call('disconnect')['ok'])
  count=len(self.bridge.calls);r=self.call('connect')
  self.assertFalse(r['ok']);self.assertIn('Fresh supervised runtime',r['error'])
  self.assertEqual(len(self.bridge.calls),count)
  self.assertIsNotNone(r['state']['vehicle']);self.assertIsNotNone(r['state']['recovery'])
 def test_failed_request_duplicate_never_retries_hardware(self):
  self.fail_after();request=self.request('step',seconds=.02)
  original=self.console.command(request);count=len(self.bridge.calls)
  self.assertEqual(self.console.command(request),original);self.assertEqual(len(self.bridge.calls),count)
  self.assertFalse(self.call('step',seconds=.02)['ok']);self.assertEqual(len(self.bridge.calls),count)
 def test_pause_retry_does_not_clear_quarantine(self):
  self.bridge.fail_pause=True;r=self.console.request_pause()['state']
  self.assertFalse(r['all_computers_paused']);self.assertFalse(r['recovery']['pause_confirmed'])
  reason=r['recovery']['reason'];self.bridge.fail_pause=False
  r=self.console.request_pause()['state']
  self.assertTrue(r['all_computers_paused']);self.assertTrue(r['recovery']['pause_confirmed'])
  self.assertEqual(r['recovery']['reason'],reason);self.assertFalse(self.call('step',seconds=.02)['ok'])
 def test_invalid_input_does_not_quarantine(self):
  r=self.call('input',computer='LM',action='input',address=-1,value=0)
  self.assertFalse(r['ok']);self.assertIsNone(r['state']['recovery'])
 def test_lost_input_confirmation_is_not_treated_as_rollback(self):
  self.fail_after('LM','input')
  r=self.call('input',computer='LM',action='input',address=13,value=0)
  self.assertFalse(r['ok']);self.assertEqual(r['state']['sequence'],0)
  self.assertTrue(r['state']['recovery']['required'])
 def test_recording_failure_retains_in_memory_evidence_and_blocks(self):
  self.console.recording_directory=Path(self.directory.name)/'not-a-directory'
  self.console.recording_directory.write_text('occupied')
  self.fail_after();r=self.call('step',seconds=.02)
  self.assertTrue(r['state']['recovery']['required'])
  self.assertIsNotNone(r['state']['recovery_evidence_error'])
  self.assertTrue(self.console.export()['state']['recovery']['required'])
