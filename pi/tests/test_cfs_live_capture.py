import tempfile,unittest,uuid
from unittest.mock import patch
import test_cfs_mission_capture as fixture
from cfs_live import LiveCfs
from mission_wire_history import verify,CLOCKS,PROGRAMS

class Bridge(fixture.Bridge):
 def __init__(self):
  super().__init__();self.closed=False
  for s in self.states.values():s.update(command_count=0,rejected_commands=0)
 def wait(self,predicate):
  for s in self.states.values():s['scheduler_ticks']+=1
  if not predicate():raise TimeoutError('test telemetry')
 def command(self,n,action,address=0,value=0):
  if action=='step':
   # Advance just the requested computer, preserving the fleet barrier contract.
   old={k:v for k,v in self.states.items() if k!=n};oldq={k:v for k,v in self.queues.items() if k!=n}
   import copy
   before=copy.deepcopy(old);queues=copy.deepcopy(oldq);self.step(address)
   self.states.update(before);self.queues.update(queues)
  self.states[n]['command_count']+=1
  return super().command(n,action,address,value)
 def close(self):self.closed=True
 def restart_computers(self):self.__init__()

def identity():
 files={}
 for n,p in PROGRAMS.items():files['runtime/cf/'+(p+'.bin' if n!='LVDC' else 'AS512-runtime.tsv')]='1'*64;files['runtime/cf/orig_'+n.lower()+'.so']='2'*64
 return dict(files=files)
class LiveCaptureTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.b=Bridge();self.c=LiveCfs(lambda:self.b,self.tmp.name,identity());self.addCleanup(self.c.close)
  self.p=patch('cfs_live.definition_identities',return_value=dict.fromkeys(CLOCKS,'3'*64));self.p.start();self.addCleanup(self.p.stop);self.call('connect')
 def call(self,name,**kw):return self.c.command(dict(command=name,request_id=str(uuid.uuid4()),revision=self.c.revision,session_id=self.c.session_id,**kw))
 def test_capture_lifecycle_matches_each_computer_and_blocks_post_close_execution(self):
  self.assertTrue(self.call('wire_record_start')['ok']);self.assertTrue(self.call('step',seconds=.04)['ok']);self.assertTrue(self.call('wire_record_stop')['ok'])
  self.assertEqual(verify(self.c.wire_recording.history.path)['frames'],dict.fromkeys(CLOCKS,2))
  r=self.call('step',seconds=.02);self.assertFalse(r['ok']);self.assertEqual(self.c.sequence,2)
  self.assertTrue(self.call('reset_fleet')['ok']);self.assertIsNone(self.c.wire_recording);self.assertTrue(self.call('step',seconds=.02)['ok'])
 def test_missing_capture_reply_quarantines_and_never_completes_record(self):
  self.call('wire_record_start');self.b.fail=('AGS','wire_pop');r=self.call('step',seconds=.02)
  self.assertFalse(r['ok']);self.assertIsNotNone(r['state']['fault']);self.assertFalse(r['state']['wire_recording']['complete']);self.assertEqual(self.b.calls.count(('AGS','wire_pop')),1)
 def test_start_after_execution_rejected_without_capture_commands(self):
  self.call('step',seconds=.02);r=self.call('wire_record_start');self.assertFalse(r['ok']);self.assertNotIn(('CM','wire_enable'),self.b.calls)
 def test_disconnect_finalizes_healthy_history(self):
  self.call('wire_record_start');self.call('step',seconds=.02);self.assertTrue(self.call('disconnect')['ok']);self.assertTrue(self.c.wire_recording.status()['complete'])
 def test_second_start_rejected_and_checkpoint_disabled(self):
  self.assertTrue(self.call('wire_record_start')['ok']);self.assertFalse(self.call('wire_record_start')['ok']);self.assertEqual(self.b.calls.count(('CM','wire_enable')),1)
  with self.assertRaisesRegex(ValueError,'Raw capture'):self.c.checkpoint()
 def test_segmented_capture_survives_rotation_and_finishes_without_reset(self):
  self.assertTrue(self.call('wire_record_start',max_bytes=100000,segment_bytes=4096)['ok'])
  self.assertTrue(self.call('step',seconds=.2)['ok']);self.assertTrue(self.call('wire_record_stop')['ok'])
  record=self.c.wire_recording
  self.assertGreater(record.status()['segments'],1)
  self.assertEqual(verify(record.history.path)['frames'],dict.fromkeys(CLOCKS,10))
  self.assertEqual(self.b.calls.count(('CM','wire_enable')),1)
 def test_invalid_storage_budget_never_enables_capture(self):
  for fields in ({'max_bytes':True},{'max_bytes':33*1024**3},{'segment_bytes':True},{'max_bytes':4096,'segment_bytes':8192}):
   self.assertFalse(self.call('wire_record_start',**fields)['ok'])
   self.assertNotIn(('CM','wire_enable'),self.b.calls)
if __name__=='__main__':unittest.main()
