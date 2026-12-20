import copy,json,unittest
from pathlib import Path
from ces_relay_evidence import assess
class RelayEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.f=json.loads((Path(__file__).parent/'fixtures/ces_relay_flights.json').read_text())
 def test_actual_flights(self):
  for f in self.f.values():self.assertTrue(assess(f)['passed'],assess(f))
 def reject(self,case,change):
  f=copy.deepcopy(self.f[case]);change(f);self.assertFalse(assess(f)['passed'])
 def test_false_fault_definition(self):self.reject('ces-delay-open',lambda f:f['final']['ces_sequence']['configuration'].__setitem__('faults',{}))
 def test_open_relay_cannot_burn(self):self.reject('ces-fire-open',lambda f:f['final']['ascent_engine'].__setitem__('burned_kg',1))
 def test_missing_original_request(self):
  def change(f):
   for row in f['trace']:row['ags_ports'][16]|=0o2000
  self.reject('ces-delay-open',change)
 def test_repeated_fire(self):
  def change(f):f['final']['ces_sequence']['events'].append(dict(seconds=9,event='ces_stage_fire'))
  self.reject('ces-delay-bypass',change)
 def test_trace_refill(self):self.reject('ces-delay-bypass',lambda f:f['trace'][50]['vehicle']['rcs'].__setitem__('fuel_kg',1000))
 def test_cancel_without_crew_contact(self):
  def change(f):
   for c in f['commands']:
    if c.get('event')=='crew_releases_abort_during_ces_outage':c['channel30']&=~0o10
  self.reject('ces-interrupted-cancelled',change)
 def test_forged_clock_pass_flag(self):self.reject('ces-delay-open',lambda f:f['clock_evidence']['computers']['LM'].__setitem__('end_cycles',0))
 def test_transfer_guard_not_optional(self):
  def change(f):
   for e in f['final']['ces_sequence']['events']:
    if e['event']=='ces_stage_fire':e['seconds']-=.02
  self.reject('ces-delay-bypass',change)
if __name__=='__main__':unittest.main()
