import sys,copy,math,itertools,unittest
from pathlib import Path
from escape_canard import EscapeCanard
from test_escape_canard import configuration,body,air
from saturn_atmosphere import SaturnAtmosphere
class ModalDampingTests(unittest.TestCase):
 def candidate(self):
  c=configuration();c['whole_vehicle_damping']=dict(ratio=.7,provenance='Explicit test closure');return EscapeCanard(c)
 def deploy(self,m,b):b.seconds=.06;m.wrench(b,.02,0.,SaturnAtmosphere(air()));b.seconds=.08
 def test_passive_damping_for_all_signed_rate_combinations(self):
  for rate in itertools.product((-.2,0.,.2),repeat=3):
   m=self.candidate();b=body();b.rigid.inertia=[[3.,0.,0.],[0.,4.,0.],[0.,0.,5.]];b.velocity=[100.,0.,0.];b.rigid.rate=list(rate);self.deploy(m,b);m.wrench(b,.02,0.,SaturnAtmosphere(air()));d=m.damping_last
   self.assertLessEqual(d['power_w'],0.);self.assertEqual(d['torque_body_nm'][0],0.)
   for i in range(3):self.assertAlmostEqual(d['coefficient_nm_s_rad'][i],1.4*math.sqrt(b.rigid.inertia[i][i]*d['stiffness_nm_rad'][i]));self.assertAlmostEqual(d['torque_body_nm'][i],-d['coefficient_nm_s_rad'][i]*rate[i])
 def test_whole_vehicle_closure_stops_when_canards_depart_with_tower(self):
  c=configuration();m=self.candidate();base=EscapeCanard(c);b=body();b.rigid.inertia=[[3.,0.,0.],[0.,4.,0.],[0.,0.,5.]];b.velocity=[100.,0.,0.];b.rigid.rate=[0.,.2,.3]
  self.deploy(m,b);self.deploy(base,b)
  for v in (m,base):v.move_to_tower([1.,0.,0.],b.seconds)
  b.name='ESCAPE_TOWER';self.assertEqual(m.wrench(b,.02,0.,SaturnAtmosphere(air())),base.wrench(b,.02,0.,SaturnAtmosphere(air())))
 def test_isolated_modal_rate_converges_to_analytic_decay(self):
  from rigid_body import RigidBody
  class UniformAir:
   def air_state(self,p,v):return .1,v
  errors=[]
  for dt in (.02,.01):
   m=self.candidate();b=body();b.velocity=[1.,0.,0.];b.rigid=RigidBody([[3.,0.,0.],[0.,4.,0.],[0.,0.,5.]],[1.,0.,0.,0.],[0.,0.,.2]);self.deploy(m,b)
   initial=b.rigid.rate[2];decay=None
   for _ in range(round(1/dt)):
    m.wrench(b,dt,0.,UniformAir());d=m.damping_last;decay=d['coefficient_nm_s_rad'][2]/5.;b.rigid.step(dt,d['torque_body_nm']);b.seconds+=dt
   errors.append(abs(b.rigid.rate[2]-initial*math.exp(-decay)))
  self.assertLess(errors[0],1e-4);self.assertLess(errors[1],errors[0]*.6)
 def test_invalid_ratios_rejected(self):
  for x in (True,0.,-1.,float('nan'),float('inf'),2.1):
   c=configuration();c['whole_vehicle_damping']=dict(ratio=x,provenance='test')
   with self.assertRaises(ValueError):EscapeCanard(c)
if __name__=='__main__':unittest.main()


