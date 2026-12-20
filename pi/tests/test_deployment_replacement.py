from pathlib import Path
import sys,json,unittest
from types import SimpleNamespace as NS
w=Path(__file__).resolve().parents[3]/'work/package2-20261114/d4280-whole-vehicle'
from saturn_escape import SaturnEscape
from escape_deployed_vehicle import DeployedVehicle
from escape_body_aero import wrench
class Tests(unittest.TestCase):
 def test_deployment_blends_without_duplicate_component_loads(self):
  c=json.loads((w/'configuration.json').read_text(encoding='utf-8'))['escape']
  for fraction in (0.,.5,1.):
   with self.subTest(fraction=fraction):
    e=SaturnEscape.__new__(SaturnEscape);e.released=True;e.release_seconds=0.;e.config=dict(c,motor_failed=True);e.mass_properties=None;e.motor_profile=None;e.motor_elapsed=20.;e.pitch=None;e.installation=None;e.fuel=0.;e.burned=0.;e.impulse=0.
    e.deployed_vehicle=DeployedVehicle(c['whole_vehicle_deployed']);e.body_rate=NS(wrench=lambda b,a:[1.,2.,3.]);e.canard=NS(deployed_at=None if fraction==0 else 2.01-fraction*.01,config={'surfaces':[]},wrench=lambda *args:([1e9]*3,[1e9]*3))
    got=[];b=NS(name='CM_ESCAPE',seconds=2.,impact=None,mass=9000.,position=[0,0,0],velocity=[100,0,20],rigid=NS(attitude=[1,0,0,0],rate=[0,0,0]),step=lambda dt,f,t:got.append((f,t)))
    a=NS(air_state=lambda p,v:(1.2,v));f0,t0,_=wrench(b,a,c['body_aerodynamics'],[0,0,0]);f1,t1=DeployedVehicle(c['whole_vehicle_deployed']).wrench(b,a,[0,0,0],[])
    e._step_body(b,.01,a)
    expected_f=[(1-fraction)*x+fraction*y for x,y in zip(f0,f1)];expected_t=[(1-fraction)*(x+z)+fraction*y for x,y,z in zip(t0,t1,[1,2,3])]
    for actual,expected in zip(got[0][0]+got[0][1],expected_f+expected_t):self.assertAlmostEqual(actual,expected,7)
if __name__=='__main__':unittest.main()
