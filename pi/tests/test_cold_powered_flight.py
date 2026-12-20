import copy,gzip,json,unittest
from pathlib import Path
from cold_powered_evidence import assess
class ColdPoweredTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  d=Path(__file__).parent/'fixtures';cls.record=json.loads(gzip.decompress((d/'cold_recovery.json.gz').read_bytes()));cls.record['flight_continuation']=json.loads(gzip.decompress((d/'cold_powered_continuation.json.gz').read_bytes()))
 def test_continuous_original_powered_flight(self):self.assertTrue(assess(self.record)['passed'],assess(self.record))
 def test_altered_flight_evidence_is_rejected(self):
  for kind in ('endpoint','force','fuel','mass','clock','step','mode','fault','stale-contact','phase','cutoff','stage','authority','vector','duration','navigation'):
   f=copy.deepcopy(self.record);c=f['flight_continuation'];rows=c['rows'];on=next(r for r in rows if r['phase']=='nominal-powered');off=next(r for r in rows if r['phase']=='off-open-maintains')
   if kind=='endpoint':c['before']['position'][0]+=1
   if kind=='force':on['after']['aps']['average_thrust_n']=0
   if kind=='fuel':on['after']['fuel']+=1
   if kind=='mass':on['after']['mass']+=1
   if kind=='clock':on['original_before_cycles']['AGS']+=10000
   if kind=='step':rows.pop(10)
   if kind=='mode':on['before']['mode']='attitude_hold'
   if kind=='fault':off['before']['command_faults']={}
   if kind=='stale-contact':next(r for r in rows if r['phase']=='disarmed-repair')['after']['aps']['command_contacts']['faults']={'off':'stuck_asserted'}
   if kind=='phase':on['phase']='unqualified'
   if kind=='cutoff':off['output16']|=0o1000
   if kind=='stage':on['after']['stage_events']=[]
   if kind=='authority':rows[-1]['input30']|=0o1000
   if kind=='vector':on['after']['velocity'][0]+=1
   if kind=='duration':c['events'].pop()
   if kind=='navigation':c['navigation']['position_words'][0]=0
   with self.subTest(kind=kind):self.assertFalse(assess(f)['passed'])
