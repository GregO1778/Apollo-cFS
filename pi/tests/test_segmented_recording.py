import copy,json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
from mission_wire_history import MissionWireHistory,verify,CLOCKS
from segmented_recording import iter_lines,manifest
from boundary_recording import checksum
from reconstruct_mission_history import reconstruct
from cfs_mission_capture import Capture,definition_identities
import test_mission_wire_history as fixture
import test_cfs_mission_capture as capture_fixture

class SegmentedTests(unittest.TestCase):
 def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.root=Path(self.tmp.name)
 def make(self,segmented=True,steps=12):
  h=fixture.header();ids=definition_identities()
  for n in CLOCKS:h['sources'][n]['definitions_sha256']=ids[n]
  r=MissionWireHistory(self.root,h,1000000,segment_bytes=4096 if segmented else None)
  for i in range(1,steps+1):
   frames={n:[dict(sequence=i,cycle=i,address=0o40 if n=='AGS' else 6,value=0)] for n in CLOCKS}
   r.append(i,dict.fromkeys(CLOCKS,i),frames,dict.fromkeys(CLOCKS,True))
  r.finish(dict.fromkeys(CLOCKS,steps));return r
 def test_rotated_parts_preserve_exact_global_bytes_and_reconstruction(self):
  a=self.make();b=self.make(False);self.assertGreater(a.record.status()['segments'],2)
  self.assertEqual(''.join(iter_lines(a.path)),b.path.read_text());self.assertEqual(verify(a.path),verify(b.path))
  sa=reconstruct(a.path,self.root/'a.jsonl');sb=reconstruct(b.path,self.root/'b.jsonl')
  self.assertEqual(sa['decoded_sha256'],sb['decoded_sha256']);self.assertEqual(sa['raw_frames'],dict.fromkeys(CLOCKS,12))
 def test_missing_corrupt_and_truncated_part_rejected(self):
  for change in ('missing','corrupt','truncated'):
   r=self.make();d=manifest(r.path);p=self.root/d['parts'][1]['file']
   if change=='missing':p.unlink()
   elif change=='corrupt':p.write_bytes(p.read_bytes().replace(b'"value": 0',b'"value": 1',1))
   else:p.write_bytes(p.read_bytes()[:-1])
   with self.assertRaises((ValueError,OSError)):verify(r.path)
 def test_reordering_or_duplicate_or_traversal_parts_rejected(self):
  for change in ('reorder','duplicate','traverse','absolute'):
   r=self.make();d=json.loads(r.path.read_text())
   if change=='reorder':d['parts'][0],d['parts'][1]=d['parts'][1],d['parts'][0]
   elif change=='duplicate':d['parts'][1]=d['parts'][0]
   elif change=='traverse':d['parts'][0]['file']='../escape.jsonl'
   else:d['parts'][0]['file']=str(self.root/'escape.jsonl')
   r.path.write_text(json.dumps(d))
   with self.assertRaises(ValueError):verify(r.path)
 def test_manifest_totals_chain_and_complete_flag_fail_closed(self):
  for field,value in [('bytes',1),('records',True),('complete',False),('last_sha256','0'*64),('segment_budget_bytes',1023)]:
   r=self.make();d=json.loads(r.path.read_text());d[field]=value;r.path.write_text(json.dumps(d))
   with self.assertRaises(ValueError):verify(r.path)
 def test_rehashed_barrier_gap_across_parts_still_rejected(self):
  import hashlib
  r=self.make();d=json.loads(r.path.read_text());prev='0'*64
  for p in d['parts']:
   path=self.root/p['file'];rows=[json.loads(s) for s in path.read_text().splitlines()]
   for row in rows:
    if row['kind']=='barrier' and row['state']['sequence']==5:row['state']['frames']['AGS'][0]['sequence']=6
    row.pop('sha256');row['previous_sha256']=prev;row['sha256']=prev=checksum(row)
   data=('\n'.join(json.dumps(x) for x in rows)+'\n').encode();path.write_bytes(data);p.update(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())
  d['last_sha256']=prev;d['bytes']=sum(p['bytes'] for p in d['parts']);r.path.write_text(json.dumps(d))
  with self.assertRaisesRegex(ValueError,'Missing'):verify(r.path)
 def test_total_budget_failure_leaves_parts_without_completed_manifest(self):
  r=MissionWireHistory(self.root,fixture.header(),100000,segment_bytes=4096);r.record.limit=r.record.size+1
  with self.assertRaises(OSError):r.append(1,dict.fromkeys(CLOCKS,1),dict.fromkeys(CLOCKS,[]),dict.fromkeys(CLOCKS,True))
  self.assertFalse(r.path.exists());self.assertFalse(r.status()['complete']);self.assertEqual(r.ledger.sequence,0);self.assertTrue(list(self.root.glob('*.jsonl')))
 def test_single_oversize_barrier_never_commits(self):
  r=MissionWireHistory(self.root,fixture.header(),1000000,segment_bytes=4096)
  frames={n:[dict(sequence=i,cycle=i,address=1,value=0) for i in range(1,101)] for n in CLOCKS}
  with self.assertRaisesRegex(OSError,'barrier'):r.append(1,dict.fromkeys(CLOCKS,100),frames,dict.fromkeys(CLOCKS,True))
  self.assertEqual(r.ledger.sequence,0);self.assertFalse(r.status()['complete']);self.assertFalse(r.path.exists())
 def test_segment_open_failure_retains_incomplete_prior_parts(self):
  r=MissionWireHistory(self.root,fixture.header(),1000000,segment_bytes=4096);r.record.segment_limit=r.record.size
  with patch.object(r.record,'_open',side_effect=OSError('disk full')):
   with self.assertRaises(OSError):r.append(1,dict.fromkeys(CLOCKS,1),dict.fromkeys(CLOCKS,[]),dict.fromkeys(CLOCKS,True))
  self.assertFalse(r.status()['complete']);self.assertFalse(r.path.exists());self.assertEqual(r.ledger.sequence,0)
 def test_capture_owner_continues_across_segments_without_reset_or_loss(self):
  b=capture_fixture.Bridge();c=Capture(b,self.root,'test',capture_fixture.sources(),1000000,segment_bytes=4096)
  for i in range(1,12):b.step(i);c.barrier(i)
  c.finish();self.assertEqual(verify(c.history.path)['frames'],dict.fromkeys(CLOCKS,11));self.assertTrue(c.status()['complete'])
  self.assertEqual(sum(action=='wire_enable' for n,action in b.calls),4)
 def test_invalid_budgets_do_not_create_recordings(self):
  for total,segment in [(10000,True),(4096,8192),(10000,100),(float('inf'),4096)]:
   with self.assertRaises(ValueError):MissionWireHistory(self.root,fixture.header(),total,segment_bytes=segment)
  self.assertEqual(list(self.root.iterdir()),[])
if __name__=='__main__':unittest.main()
