import copy,json,unittest
from pathlib import Path
from ags_pressure_loss_evidence import assess
class PressureEvidenceTests(unittest.TestCase):
 def fixture(self):return json.loads((Path(__file__).parent/'fixtures/ags-pressure-loss-trace.json').read_text())
 def test_recorded_original_engine_trace(self):self.assertTrue(assess(self.fixture())['passed'])
 def test_chronology_inventory_and_clock_corruption_rejected(self):
  for case in ('epoch','fuel','helium','clock','final','staging','nan'):
   with self.subTest(case=case):
    f=self.fixture()
    if case=='epoch':next(x for x in f['commands'] if x.get('event')=='inject_internal_helium_leak')['seconds']=-1
    if case=='fuel':f['trace'][-2]['vehicle']['fuel_kg']+=5
    if case=='helium':f['trace'][0]['vehicle']['flight_services']['helium_storage_kg']+=1
    if case=='clock':f['clock_evidence']['computers']['AGS']['end_cycles']=0
    if case=='final':f['final']['fuel_kg']+=1
    if case=='staging':f['final']['stage_events']*=2
    if case=='nan':f['trace'][0]['seconds']=float('nan')
    self.assertFalse(assess(f)['passed'])
 def test_missing_actual_inhibition_and_missing_evidence_rejected(self):
  f=self.fixture()
  for row in f['trace']:row['vehicle']['ascent_engine']['average_thrust_n']=1.
  f['final']=copy.deepcopy(f['trace'][-1]['vehicle']);self.assertFalse(assess(f)['passed']);self.assertFalse(assess({})['passed'])
if __name__=='__main__':unittest.main()
