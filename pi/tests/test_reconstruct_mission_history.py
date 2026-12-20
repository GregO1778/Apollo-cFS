import json,tempfile,unittest
from pathlib import Path
from mission_wire_history import MissionWireHistory,CLOCKS,PROGRAMS
from cfs_mission_capture import definition_identities
from reconstruct_mission_history import reconstruct

class ReconstructionTests(unittest.TestCase):
 def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.root=Path(self.tmp.name)
 def history(self,wrong=False):
  identities=definition_identities()
  if wrong:identities['AGS']='0'*64
  h=dict(session_id='test',sequence=0,format='apollo-wire-history-v1',sources={n:dict(program=PROGRAMS[n],clock_seconds=list(c),image_sha256='1'*64,engine_sha256='2'*64,definitions_sha256=identities[n]) for n,c in CLOCKS.items()},initial_cycles=dict.fromkeys(CLOCKS,0),initial_writes=dict.fromkeys(CLOCKS,0))
  r=MissionWireHistory(self.root,h);frames=dict(CM=[],LM=[],AGS=[dict(sequence=1,cycle=1,address=0o37,value=12<<12),dict(sequence=2,cycle=2,address=0o36,value=2),dict(sequence=3,cycle=3,address=0o40,value=0o777777&~0o2000)],LVDC=[dict(sequence=1,cycle=1,address=6,value=0),dict(sequence=2,cycle=2,address=8,value=4)])
  r.append(1,dict.fromkeys(CLOCKS,4),frames,dict.fromkeys(CLOCKS,True));r.finish({n:len(v) for n,v in frames.items()});return r.path
 def test_reconstruction_preserves_exact_clocks_and_engine_contact_event(self):
  path=self.history();out=self.root/'decoded.jsonl';s=reconstruct(path,out);self.assertEqual(s['raw_frames']['AGS'],3);self.assertEqual(s['raw_frames']['LVDC'],2)
  rows=[json.loads(x) for x in out.read_text().splitlines()];ags=[r for r in rows if r['computer']=='AGS'];self.assertEqual(ags[1]['event']['scaled_value'],128);self.assertEqual(ags[2]['computer_seconds'],dict(numerator=3,denominator=1024000));self.assertTrue(ags[2]['event']['asserted']['engine_on']);self.assertFalse(s['physical_decode_complete'])
  with self.assertRaises(ValueError):reconstruct(path,out)
 def test_definition_mismatch_does_not_publish_output(self):
  path=self.history(True);out=self.root/'decoded.jsonl'
  with self.assertRaisesRegex(ValueError,'definitions'):reconstruct(path,out)
  self.assertFalse(out.exists());self.assertFalse(out.with_name(out.name+'.partial').exists())
 def test_output_limit_retains_only_explicit_partial(self):
  path=self.history();out=self.root/'limited.jsonl'
  with self.assertRaises(OSError):reconstruct(path,out,1024)
  self.assertFalse(out.exists());self.assertTrue(out.with_name(out.name+'.partial').exists());self.assertFalse(out.with_name(out.name+'.summary.json').exists())
 def test_corruption_is_rejected_before_decoding(self):
  path=self.history();path.write_bytes(path.read_bytes().replace(b'"value": 2',b'"value": 3'));out=self.root/'bad.jsonl'
  with self.assertRaisesRegex(ValueError,'integrity'):reconstruct(path,out)
  self.assertFalse(out.exists())
if __name__=='__main__':unittest.main()
