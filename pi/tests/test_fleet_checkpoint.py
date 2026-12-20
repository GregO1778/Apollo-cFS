import copy,unittest,uuid
from cfs_live import LiveCfs
from fleet_checkpoint import capture,digest,structural,validate
from test_cfs_live import FakeBridge
from navigation_link import NavigationLink
from fractions import Fraction

class FleetCheckpointTests(unittest.TestCase):
 def setUp(self):self.controllers=[]
 def tearDown(self):
  for c in self.controllers:
   if c.bridge:c.bridge.hook=None
   c.close()
 def new(self,identity=None):
  b=FakeBridge();b.states['LM']['state']['cdu']=[0,0,0];b.states['AGS']['state']['angle_inputs']=[0,0,0]
  c=LiveCfs(lambda:b,runtime_identity=identity or {'test':'same-build'})
  self.controllers.append(c);self.call(c,'connect');return c
 def call(self,c,name,**kw):
  r=c.command(dict(command=name,revision=c.revision,session_id=c.session_id,request_id=str(uuid.uuid4()),**kw))
  self.assertTrue(r['ok'],r.get('error'));return r
 def test_coupled_restore_and_continuation_match(self):
  a=self.new();self.call(a,'step',seconds=.04);self.call(a,'vehicle',configuration={})
  self.call(a,'navigation');self.call(a,'attitude');self.call(a,'step',seconds=.06)
  saved=a.checkpoint();b=self.new();self.call(b,'restore_checkpoint',checkpoint=saved)
  self.assertEqual(capture(a),capture(b))
  self.assertEqual(b.last_restore['status'],'verified')
  for c in (a,b):self.call(c,'step',seconds=.1)
  self.assertEqual(capture(a),capture(b))
  second=b.checkpoint();c=self.new();self.call(c,'restore_checkpoint',checkpoint=second)
  self.assertEqual(capture(b),capture(c))
 def test_pending_link_words_are_not_hidden_by_summary(self):
  link=NavigationLink();link.transmit(15,120)
  before=structural(link);link.pending[0]=(Fraction(1,2),16)
  self.assertNotEqual(before,structural(link))
 def test_tamper_and_identity_rejected_before_hardware(self):
  a=self.new();self.call(a,'step',seconds=.02);saved=a.checkpoint()
  b=self.new();count=len(b.bridge.calls)
  bad=copy.deepcopy(saved);bad['body']['operations'][0]['command']['seconds']=.04
  for bundle in (bad,dict(saved,body=dict(saved['body'],identity={'test':'other'}))):
   r=b.command(dict(command='restore_checkpoint',checkpoint=bundle,revision=b.revision,session_id=b.session_id,request_id=str(uuid.uuid4())))
   self.assertFalse(r['ok']);self.assertIsNone(b.fault);self.assertEqual(len(b.bridge.calls),count)
 def test_nonpristine_runtime_rejected(self):
  a=self.new();saved=a.checkpoint();b=self.new();self.call(b,'step',seconds=.02)
  with self.assertRaisesRegex(AssertionError,'pristine'):self.call(b,'restore_checkpoint',checkpoint=saved)
 def test_divergence_quarantines_and_no_further_execution(self):
  a=self.new();self.call(a,'step',seconds=.02);saved=a.checkpoint()
  saved['body']['operations'][0]['state_hash']='0'*64;saved['sha256']=digest(saved['body'])
  b=self.new()
  with self.assertRaisesRegex(AssertionError,'diverged'):self.call(b,'restore_checkpoint',checkpoint=saved)
  self.assertIsNotNone(b.fault);self.assertEqual(b.last_restore['status'],'failed')
  with self.assertRaises(ValueError):b.checkpoint()
 def test_cancelled_execution_not_checkpointable(self):
  a=self.new()
  a.bridge.hook=lambda n,action:a.request_pause() if action=='step' and n=='CM' else None
  self.call(a,'step',seconds=1)
  with self.assertRaisesRegex(ValueError,'Interrupted'):a.checkpoint()
 def test_observation_ticks_do_not_break_restore(self):
  a=self.new();self.call(a,'step',seconds=.02)
  for _ in range(5):a.refresh()
  saved=a.checkpoint();b=self.new();self.call(b,'restore_checkpoint',checkpoint=saved)
  self.assertEqual(capture(a),capture(b))
 def test_no_identity_disables_checkpoint(self):
  b=FakeBridge();c=LiveCfs(lambda:b);self.controllers.append(c);self.call(c,'connect')
  with self.assertRaisesRegex(ValueError,'identified'):c.checkpoint()

class ReloadTests(unittest.TestCase):
 setUp=FleetCheckpointTests.setUp
 tearDown=FleetCheckpointTests.tearDown
 new=FleetCheckpointTests.new
 call=FleetCheckpointTests.call
 def test_reload_resets_coupling_and_changes_session(self):
  a=self.new();self.call(a,'step',seconds=.02);self.call(a,'vehicle',configuration={})
  saved=a.checkpoint();session=a.session_id
  def restart():a.bridge.states=copy.deepcopy(FakeBridge().states);a.bridge.states['LM']['state']['cdu']=[0,0,0];a.bridge.states['AGS']['state']['angle_inputs']=[0,0,0]
  a.bridge.restart_computers=restart
  self.call(a,'reset_fleet')
  self.assertNotEqual(session,a.session_id);self.assertIsNone(a.vehicle);self.assertEqual(a.sequence,0)
  self.call(a,'restore_checkpoint',checkpoint=saved)
  self.assertEqual(capture(a),saved['body']['expected'])
 def test_changed_files_rejected_before_reset(self):
  a=self.new();a.identity_check=lambda:{'test':'changed'};before=len(a.bridge.calls)
  with self.assertRaisesRegex(AssertionError,'files changed'):self.call(a,'reset_fleet')
  self.assertEqual(len(a.bridge.calls),before);self.assertIsNone(a.fault)
 def test_failed_reload_cannot_clear_quarantine(self):
  a=self.new()
  def fail():raise TimeoutError('reload failed')
  a.bridge.restart_computers=fail
  with self.assertRaisesRegex(AssertionError,'reload failed'):self.call(a,'reset_fleet')
  self.assertIsNotNone(a.fault)
 def test_unknown_replay_operation_rejected_before_writes(self):
  a=self.new();saved=a.checkpoint()
  saved['body']['operations']=[dict(command={'command':'reset_fleet'},state_hash='0'*64)]
  saved['sha256']=digest(saved['body']);before=len(a.bridge.calls)
  with self.assertRaisesRegex(AssertionError,'Unsupported replay'):self.call(a,'restore_checkpoint',checkpoint=saved)
  self.assertEqual(len(a.bridge.calls),before)

if __name__=='__main__':unittest.main()
