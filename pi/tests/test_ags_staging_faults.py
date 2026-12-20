import copy,itertools,math,unittest
from ags_staging_faults import ACTIONS,CASES,configure,outcomes
from lm_staging import LmStaging
from lm_flight_services import estimate,LmFlightServices
from lunar_environment import LunarEnvironment
from test_lm_ces_staging import configuration
from test_propulsion_separation import state

class EdsIntegratedTests(unittest.TestCase):
 def test_all_256_power_and_grouped_failure_combinations(self):
  base=configuration()['staging_sequence']
  for bits in itertools.product((False,True),repeat=8):
   c=copy.deepcopy(base)
   for i,n in enumerate(('A','B')):
    c['channels'][n]['powered']=bits[i]
    c['channels'][n]['failures']=dict(zip(ACTIONS,bits[2+3*i:5+3*i]))
   expected=outcomes(c['channels']);m=LmStaging(c);m.command(True,False,True,True)
   self.assertEqual(m.deadfaced,expected['deadfaced'],bits)
   self.assertEqual(m.advance(.04),expected['released'],bits)
   self.assertTrue(all(c['channels'][e['channel']]['powered'] for e in m.events),bits)
 def test_failed_deadface_is_distinct_from_physical_cable_break(self):
  c=configuration();c['flight_services']=estimate();c=configure(c,'eds-both-deadface-failed');m=LunarEnvironment(c)
  for _ in range(10):m.step(.02,0o777777,state(False))
  self.assertTrue(m.separated);self.assertFalse(m.staging_sequence.deadfaced)
  self.assertTrue(m.flight_services.detached);self.assertTrue(m.flight_services.power_available)
  events=[x for x in m.flight_services.events if x['event']=='descent_supply_cut_at_separation']
  self.assertEqual(len(events),1);self.assertAlmostEqual(events[0]['seconds'],m.stage_events[0]['seconds'])
  self.assertFalse(any(x['event']=='descent_supply_disconnected' for x in m.flight_services.events))
 def test_failed_release_can_deadface_without_creating_a_departed_body(self):
  for case in ('eds-both-structure-failed','eds-both-cut-failed'):
   c=configuration();c['flight_services']=estimate();m=LunarEnvironment(configure(c,case))
   for _ in range(10):m.step(.02,0o777777,state(False))
   self.assertFalse(m.separated);self.assertIsNone(m.released_body);self.assertEqual(m.fuel,c['fuel_kg'])
   self.assertTrue(m.flight_services.detached);self.assertTrue(m.staging_sequence.deadfaced)
   self.assertFalse(any(e['event']=='descent_supply_cut_at_separation' for e in m.flight_services.events))
 def test_all_declared_fault_classes_reach_expected_physical_outcomes(self):
  for case in CASES:
   c=configuration();c['flight_services']=estimate();c=configure(c,case);m=LunarEnvironment(c);expected=outcomes(c['staging_sequence']['channels'])
   for _ in range(10):m.step(.02,0o777777,state(False))
   self.assertEqual(m.separated,expected['released'],case)
   self.assertEqual(m.staging_sequence.deadfaced,expected['deadfaced'],case)
   self.assertEqual(m.flight_services.detached,expected['descent_disconnected'],case)
 def test_invalid_disconnect_epoch_or_cause_is_atomic(self):
  m=LmFlightServices(estimate());m.command(0);m.advance(.02);before=m.snapshot()
  for seconds,cause in [(float('nan'),False),(True,False),(.02,1)]:
   with self.assertRaises(ValueError):m.disconnect_descent(seconds,physical_separation=cause)
   self.assertEqual(m.snapshot(),before)
if __name__=='__main__':unittest.main()
