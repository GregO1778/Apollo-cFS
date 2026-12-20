import copy,json,math,unittest
from pathlib import Path
from ags_atca import AgsAtca,estimate
from lm_control_data import rcs_configuration
from lunar_environment import LunarEnvironment
from rigid_body import cross

class AtcaPulseResponseTests(unittest.TestCase):
 def config(self):
  c=estimate();c.update(minimum_hold_s=.08,pulse_acceleration_rad_s2=[.5,.5,.5]);return c
 def test_small_rate_error_coasts_instead_of_overshooting_with_full_pulse(self):
  a=AgsAtca(self.config());jets=rcs_configuration([6.3,0,0])['jets'];a.commands(0,[0]*17,[.015,0,0],jets,True,0o77777)
  self.assertEqual(a.words,[0,0]);a.commands(.08,[0]*17,[.025,0,0],jets,True,0o77777);self.assertNotEqual(a.words,[0,0])
 def test_held_pulse_is_not_shortened_but_power_removes_outputs_immediately(self):
  a=AgsAtca(self.config());jets=rcs_configuration([6.3,0,0])['jets'];on=a.commands(0,[0]*17,[.04,0,0],jets,True,0o77777);self.assertNotEqual(on,[0,0]);self.assertEqual(a.commands(.02,[0]*17,[0,0,0],jets,True,0o77777),on)
  a.set_power(False,.03);self.assertEqual(a.deliver(False),[0,0]);self.assertEqual(a.words,[0,0]);a.set_power(True,.04);self.assertEqual(a.commands(.04,[0]*17,[0,0,0],jets,True,0o77777),[0,0])
 def test_owner_disconnect_overrides_held_pulse(self):
  a=AgsAtca(self.config());jets=rcs_configuration([6.3,0,0])['jets'];self.assertNotEqual(a.commands(0,[0]*17,[.04,0,0],jets,True,0o77777),[0,0]);self.assertEqual(a.commands(.02,[0]*17,[.04,0,0],jets,False,0o77777),[0,0])
 def test_invalid_nominal_pulse_acceleration_rejected(self):
  for value in (None,[],[.5,.5],[.5,.5,0],[.5,-1,.5],[True,.5,.5],[float('inf'),.5,.5],[float('nan'),.5,.5],['.5',.5,.5]):
   c=self.config();c['pulse_acceleration_rad_s2']=value
   with self.subTest(value=value),self.assertRaises(ValueError):AgsAtca(c)
 def test_no_option_preserves_small_error_firing(self):
  c=self.config();del c['pulse_acceleration_rad_s2'];a=AgsAtca(c);jets=rcs_configuration([6.3,0,0])['jets'];self.assertNotEqual(a.commands(0,[0]*17,[.015,0,0],jets,True,0o77777),[0,0])
 def test_deadband_larger_than_quantum_still_governs(self):
  c=self.config();c['rate_deadband_rad_s']=.03;a=AgsAtca(c);jets=rcs_configuration([6.3,0,0])['jets'];self.assertEqual(a.commands(0,[0]*17,[.025,0,0],jets,True,0o77777),[0,0])
 def test_original_error_word_is_not_rewritten(self):
  a=AgsAtca(self.config());p=[0]*17;p[8]=0o400400;a.commands(0,p,[0,0,0],rcs_configuration([6.3,0,0])['jets'],True,0o77777);self.assertEqual(p[8],0o400400);self.assertAlmostEqual(a.error[0],-.26179938/512)
 def test_multiaxis_takeover_power_loss_and_centering_remain_bounded(self):
  c=json.loads((Path(__file__).parent/'fixtures/ags_atca_pulse_bench.json').read_text());torques=[cross(j['location_body_m'],[j['thrust_n']*x for x in j['direction_body']]) for j in c['rcs']['jets']];inertia=c['attached_stage']['rigid_separation']['retained_inertia_kg_m2'];nominal=[2*max(abs(t[k]) for t in torques)/inertia[k][k] for k in range(3)]
  for hold in (.02,.08):
   for deadband in (.001,.004):
    cfg=copy.deepcopy(c);cfg['body_rate_rad_s']=[.0322,.0252,.0252];cfg['ags_atca'].update(minimum_hold_s=hold,rate_deadband_rad_s=deadband,pulse_acceleration_rad_s2=nominal);m=LunarEnvironment(cfg);m.separate();maximum=[0.,0.]
    for i in range(150):
     state=dict(channel30=0o1014,channel32=0o77777,channel11=0,channel12=0,channel5=0,channel6=0,input31=0o37776 if i<100 else 0o37777,ags_ports=[0]*17);m.ags_atca.set_power(not 20<=i<40,m.elapsed);m.step(.02,0o777777,state)
     if 90<=i<100:maximum[0]=max(maximum[0],max(abs(v-(.1 if k==1 else 0)) for k,v in enumerate(m.rate)))
     if i>=140:maximum[1]=max(maximum[1],max(abs(v) for v in m.rate))
    with self.subTest(hold=hold,deadband=deadband):self.assertLess(max(maximum),.025)
if __name__=='__main__':unittest.main()
