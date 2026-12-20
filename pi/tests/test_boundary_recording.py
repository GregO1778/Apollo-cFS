import json,tempfile,unittest,uuid
from pathlib import Path
from boundary_recording import BoundaryRecording,verify
from cfs_live import LiveCfs
from test_cfs_live import FakeBridge

class RecordingTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
  self.bridge=FakeBridge();self.c=LiveCfs(lambda:self.bridge,self.tmp.name);self.addCleanup(self.c.close)
 def command(self,name,**kw):return self.c.command(dict(command=name,request_id=str(uuid.uuid4()),session_id=self.c.session_id,revision=self.c.revision,**kw))
 def test_records_every_confirmed_barrier_and_final_state(self):
  self.command('connect');self.command('record_start');self.command('step',seconds=.06);self.command('record_stop')
  r=verify(self.c.recording.path);self.assertEqual(r['barriers'],3);self.assertEqual(r['last_sequence'],3)
  rows=[json.loads(x) for x in self.c.recording.path.read_text().splitlines()]
  self.assertEqual(set(rows[1]['state']['computers']),{'LM','CM','AGS','LVDC'})
  self.assertTrue(self.c.snapshot()['recording']['complete'])
 def test_duplicate_start_does_not_replace_active_record(self):
  self.command('connect');self.command('record_start');path=self.c.recording.path
  self.assertFalse(self.command('record_start')['ok']);self.assertEqual(path,self.c.recording.path)
 def test_full_disk_or_limit_faults_and_pauses_after_confirmed_barrier(self):
  self.command('connect');self.command('record_start');self.c.recording.limit=self.c.recording.size+1
  r=self.command('step',seconds=.06);self.assertFalse(r['ok']);self.assertEqual(r['state']['sequence'],1)
  self.assertTrue(r['state']['all_computers_paused']);self.assertFalse(r['state']['recording']['complete'])
  with self.assertRaisesRegex(ValueError,'Incomplete'):verify(self.c.recording.path)
 def test_disconnect_finalizes_and_reconnect_can_start_new_file(self):
  self.command('connect');self.command('record_start');old=self.c.recording.path
  self.command('disconnect');self.assertEqual(verify(old)['barriers'],0)
  self.command('connect');self.command('record_start');self.assertNotEqual(old,self.c.recording.path)
 def test_corruption_and_truncation_rejected(self):
  self.command('connect');self.command('record_start');self.command('record_stop');path=self.c.recording.path;data=path.read_text()
  path.write_text(data.replace('Linux cFS','Other cFS'))
  with self.assertRaises(ValueError):verify(path)
  path.write_text(data.splitlines()[0]+'\n')
  with self.assertRaises(ValueError):verify(path)
 def test_invalid_final_state_cannot_claim_complete(self):
  record=BoundaryRecording(self.tmp.name,dict(session_id='test',sequence=0))
  with self.assertRaises(ValueError):record.finish(dict(session_id='test',sequence=0,bad=float('nan')))
  self.assertFalse(record.status()['complete']);self.assertIsNotNone(record.error)

if __name__=='__main__':unittest.main()
