import copy,unittest
from escape_recovery_evidence import assess
from test_escape_recovery import configuration
from saturn_flight import SaturnFlight
class RecoveryEvidenceTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  c=configuration();c['position_m']=[1000050.,0.,0.];c['velocity_m_s']=[0.,0.,0.];c['mu_m3_s2']=1e12
  p=SaturnFlight(c);p.ground_ignite()
  for i in range(1100):p.advance((i+1)*.02)
  cls.sample=p.snapshot()
 def test_unmodified_continuous_escape_contact_passes(self):self.assertTrue(assess(self.sample,require_contact=True)['passed'])
 def test_inventory_clock_momentum_and_contact_mutations_fail(self):
  for kind in ('mass','clock','momentum','contact','duplicate','nan'):
   with self.subTest(kind=kind):
    p=copy.deepcopy(self.sample);e=p['escape'];r=e['recovery'];cm=next(x for x in p['released_bodies'] if x['name']=='CM_ABORT')
    if kind=='mass':cm['mass_kg']+=1.
    elif kind=='clock':cm['seconds']+=.02
    elif kind=='momentum':r['released_mass_ledger'][0]['linear_momentum_kg_m_s'][0]+=1.
    elif kind=='contact':r['landing']['impact']['velocity_inertial_m_s'][0]+=1.
    elif kind=='duplicate':r['landing']['events'].append(copy.deepcopy(r['landing']['events'][-1]))
    else:cm['mass_kg']=float('nan')
    self.assertFalse(assess(p,require_contact=True)['passed'])
 def test_missing_records_fail_closed(self):self.assertFalse(assess({},require_contact=True)['passed'])
if __name__=='__main__':unittest.main()
