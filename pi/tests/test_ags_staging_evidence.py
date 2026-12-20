import copy,json,unittest
from pathlib import Path
from ags_staging_evidence import assess

class EdsAuditTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.saved=json.loads((Path(__file__).parent/'fixtures/eds_deadface_audit.json').read_text())['flight']
 def test_real_engine_sample_is_accepted(self):
  self.assertTrue(assess(self.saved)['passed'],assess(self.saved))
 def reject(self,mutate):
  f=copy.deepcopy(self.saved);mutate(f)
  self.assertFalse(assess(f)['passed'])
 def test_omitted_physical_cable_break_is_rejected(self):
  def change(f):
   f['final']['flight_services']['events']=[e for e in f['final']['flight_services']['events'] if e['event']!='descent_supply_cut_at_separation']
   f['trace'][-1]['vehicle']=copy.deepcopy(f['final'])
  self.reject(change)
 def test_fabricated_deadface_success_is_rejected(self):
  def change(f):
   f['final']['staging_sequence']['deadfaced']=True
   f['trace'][-1]['vehicle']=copy.deepcopy(f['final'])
  self.reject(change)
 def test_transient_live_descent_feed_after_release_is_rejected(self):
  def change(f):
   row=next(x for x in f['trace'][:-1] if x['vehicle']['stage_events'])
   row['vehicle']['flight_services']['descent_disconnected']=False
  self.reject(change)
 def test_original_clock_reset_is_rejected(self):
  self.reject(lambda f:f['clock_evidence']['computers']['AGS'].__setitem__('end_cycles',0))
 def test_propellant_refill_is_rejected(self):
  self.reject(lambda f:f['trace'][1]['vehicle'].__setitem__('fuel_kg',999999))
 def test_missing_redundant_channel_is_rejected(self):
  self.reject(lambda f:f['final']['configuration']['staging_sequence']['channels'].pop('B'))
 def test_wrong_physical_release_epoch_is_rejected(self):
  def change(f):
   f['final']['stage_events'][0]['seconds']+=.02
   f['trace'][-1]['vehicle']=copy.deepcopy(f['final'])
  self.reject(change)
 def test_original_ignition_request_required(self):
  def change(f):
   for row in f['trace']:row['ags_ports'][16]=0o777777
  self.reject(change)
if __name__=='__main__':unittest.main()
