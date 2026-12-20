import copy,unittest
from physical_state_copy import clone
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from saturn_stage_downlinks import estimate
class CopyTests(unittest.TestCase):
 def test_alias_and_cycle_preservation(self):
  a=[];d={'a':a,'b':a};a.append(d);q=clone(d,{});self.assertIs(q['a'],q['b']);self.assertIs(q['a'][0],q);self.assertIsNot(q,d)
 def test_memo_preserves_declared_read_only_definitions(self):
  fixed={'k':[1]};q=clone({'x':fixed,'mutable':[2]},{id(fixed):fixed});self.assertIs(q['x'],fixed)
 def test_mutation_does_not_change_parent(self):
  c=configuration();c['stage_downlinks']=estimate(c['radius_m']);p=SaturnFlight(c);p.ground_ignite();p.advance(.02);before=p.snapshot();q=clone(p,{})
  self.assertEqual(q.snapshot(),before);q.advance(.04);self.assertEqual(p.snapshot(),before);self.assertNotEqual(q.snapshot(),before)
 def test_fallback_copy_hooks_are_honored(self):
  class Hook:
   def __deepcopy__(self,memo):return ['hook']
  self.assertEqual(clone(Hook(),{}),['hook'])
 def test_flight_matches_standard_copy_across_release(self):
  p=SaturnFlight(configuration());p.propulsion.stages['SIC']['separation_due']=.01;a=copy.deepcopy(p);b=clone(p,{})
  for _ in range(20):a.advance(a.seconds+.02);b.advance(b.seconds+.02)
  self.assertEqual(a.snapshot(),b.snapshot());self.assertEqual(p.seconds,0.)
if __name__=='__main__':unittest.main()
