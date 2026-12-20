import copy,json,tempfile,unittest
from pathlib import Path
from mission_wire_history import MissionWireHistory,Ledger,verify,CLOCKS,PROGRAMS
from boundary_recording import checksum

def header():return dict(session_id='test',sequence=0,format='apollo-wire-history-v1',sources={n:dict(program=PROGRAMS[n],clock_seconds=list(c),image_sha256='1'*64,engine_sha256='2'*64,definitions_sha256='3'*64) for n,c in CLOCKS.items()},initial_cycles={n:0 for n in CLOCKS},initial_writes={n:0 for n in CLOCKS})
def frame(seq=1,cycle=1):return dict(sequence=seq,cycle=cycle,address=0o34,value=0o77774)
class HistoryTests(unittest.TestCase):
 def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
 def record(self):return MissionWireHistory(self.tmp.name,header())
 def append(self,r,frames=None):r.append(1,{n:2 for n in CLOCKS},{n:[frame()] for n in CLOCKS} if frames is None else frames,{n:True for n in CLOCKS})
 def test_every_word_and_exact_clock_reconcile(self):
  r=self.record();self.append(r);r.finish({n:1 for n in CLOCKS});v=verify(r.path);self.assertEqual(v['frames'],{n:1 for n in CLOCKS});self.assertEqual(v['computer_seconds']['LM'],dict(numerator=3,denominator=128000));self.assertTrue(v['output_counts_reconciled'])
 def test_missing_duplicate_reversed_outside_cycle_fail_atomically(self):
  for bad in (frame(2),frame(1,3),dict(frame(),sequence=True),dict(frame(),value=-1)):
   r=self.record();frames={n:[frame()] for n in CLOCKS};frames['LM']=[bad]
   with self.assertRaises(ValueError):self.append(r,frames)
   self.assertEqual(r.ledger.sequence,0);r.record.stream.close()
 def test_incomplete_drain_and_output_count_gap_fail(self):
  r=self.record()
  with self.assertRaises(ValueError):r.append(1,{n:2 for n in CLOCKS},{n:[] for n in CLOCKS},{n:n!='AGS' for n in CLOCKS})
  self.append(r)
  with self.assertRaisesRegex(ValueError,'reconcile'):r.finish({n:2 for n in CLOCKS})
  self.assertTrue(r.record.active);r.record.stream.close()
  with self.assertRaisesRegex(ValueError,'Incomplete'):verify(r.path)
 def test_rehashed_structural_gap_is_rejected_independently(self):
  r=self.record();self.append(r);r.finish({n:1 for n in CLOCKS});rows=[json.loads(x) for x in r.path.read_text().splitlines()];rows[1]['state']['frames']['LM'][0]['sequence']=2;previous='0'*64
  for row in rows:row.pop('sha256');row['previous_sha256']=previous;row['sha256']=previous=checksum(row)
  r.path.write_text('\n'.join(json.dumps(x) for x in rows)+'\n')
  with self.assertRaisesRegex(ValueError,'Missing'):verify(r.path)
 def test_limit_stops_without_committing_ledger(self):
  r=self.record();r.record.limit=r.record.size+1
  with self.assertRaises(OSError):self.append(r)
  self.assertFalse(r.status()['complete']);self.assertEqual(r.ledger.sequence,0)
 def test_boolean_or_float_clock_identity_rejected(self):
  for target in ('sequence','clock'):
   h=header()
   if target=='sequence':h['sequence']=False
   else:h['sources']['LM']['clock_seconds']=[12.,1024000]
   with self.assertRaises(ValueError):Ledger(h)
  r=self.record();self.append(r)
  row=dict(session_id='test',sequence=1,cycles={n:2. for n in CLOCKS},output_writes={n:1 for n in CLOCKS})
  with self.assertRaises(ValueError):r.ledger.finish(row)
  r.record.stream.close()
 def test_wrong_program_clock_or_origin_rejected(self):
  for change in ('clock','program','origin'):
   h=header()
   if change=='clock':h['sources']['LM']['clock_seconds']=[1,1]
   elif change=='program':h['sources']['LM']['program']='Artemis072'
   else:h['initial_cycles']['LM']=1
   with self.assertRaises(ValueError):Ledger(h)
if __name__=='__main__':unittest.main()
