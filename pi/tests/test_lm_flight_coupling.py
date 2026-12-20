import copy,unittest
from lm_flight_coupling import propagate_outputs,PhysicalLmCoupling
from lunar_environment import LunarEnvironment
from descent_acceptance import configuration
class OutputCouplingTests(unittest.TestCase):
 def test_sub_boundary_engine_edge_has_correct_impulse(self):
  c=configuration();c['descent_engine']['response_s']=0
  m=LunarEnvironment(c);s=dict(channel30=0,channel11=0,throttle=dict(positive=0,negative=0,zero=0))
  propagate_outputs(m,s,[dict(cycle=5,address=0o11,value=0o10000),dict(cycle=15,address=0o11,value=0)],0,20,1000)
  self.assertAlmostEqual(m.descent_engine.burned,20000*.01/(300*9.80665))
  self.assertEqual(s['channel11'],0)
 def test_rational_clock_boundary_allows_ceiling_but_not_two_extra_cycles(self):
  hz=1024000/12;m=LunarEnvironment(configuration())
  state=dict(channel30=0,channel11=0,throttle=dict(positive=0,negative=0,zero=0))
  propagate_outputs(m,state,[],0,1707,hz)
  before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):propagate_outputs(m,state,[],1707,3415,hz)
  self.assertEqual(m.snapshot(),before)
 def test_first_throttle_edge_at_boundary_is_not_lost(self):
  c=configuration();c['descent_engine']['response_s']=0
  m=LunarEnvironment(c);s=dict(channel30=0,channel11=0o10000,throttle=dict(positive=20,negative=0,zero=0))
  result=propagate_outputs(m,s,[dict(cycle=0,address=0o255,value=0o15)],0,20,1000)
  self.assertAlmostEqual(m.descent_engine.command,.501)
  self.assertEqual(result['output_state']['throttle']['positive'],21)
  self.assertEqual(s['throttle']['positive'],20)
 def test_invalid_event_order_rejected_before_vehicle_mutation(self):
  m=LunarEnvironment(configuration());before=copy.deepcopy(m.snapshot())
  with self.assertRaises(ValueError):propagate_outputs(m,{},[dict(cycle=10,address=5,value=0),dict(cycle=9,address=5,value=1)],0,20,1000)
  self.assertEqual(m.snapshot(),before)
class CouplingInitializationTests(unittest.TestCase):
 def test_capture_and_counter_reference_required(self):
  from types import SimpleNamespace
  state=dict(channel12=0,sensors=dict(cdu=[0,0,0]))
  computer=SimpleNamespace(program='Luminary210',wire_capture_enabled=False,status=lambda:state,advance=lambda *a:None)
  model=LunarEnvironment(configuration())
  with self.assertRaisesRegex(ValueError,'capture'):PhysicalLmCoupling(computer,model)
  computer.wire_capture_enabled=True
  link=PhysicalLmCoupling(computer,model)
  self.assertEqual(link.counts,[0,0,0])
  state['sensors']['cdu'][1]=1
  with self.assertRaisesRegex(ValueError,'must agree'):PhysicalLmCoupling(computer,model)
  state['sensors']['cdu'][1]=0;state['channel12']=0o20
  with self.assertRaisesRegex(ValueError,'zeroing'):PhysicalLmCoupling(computer,model)
if __name__=='__main__':unittest.main()

