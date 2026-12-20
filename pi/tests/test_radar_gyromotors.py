import copy,math,unittest
from radar_gyromotors import GyromotorAssembly
from radar_tracking_electronics import TrackingElectronics
from test_radar_tracking_electronics import electronics,configuration,los
from test_radar_antenna_control import gimbal,state
from antenna_acquisition import AntennaAcquisition

def motors():
 return dict(units=[dict(bias_rad_s=0.,scale_ppm=0.,time_constant_s=.02,warmup_seconds=.04) for _ in range(4)],selection=[0,0],provenance='Engineering estimate: paired orthogonal antenna tangent axes; TN D-6849 redundant gyromotor architecture')
class GyromotorTests(unittest.TestCase):
 def test_all_four_units_have_independent_response(self):
  c=motors()
  for i,u in enumerate(c['units']):u.update(bias_rad_s=i*.001,scale_ppm=i*100.,time_constant_s=.01*(i+1))
  m=GyromotorAssembly(c)
  for i in range(51):m.measure(i*.02,[.01,-.02])
  for j,u in enumerate(c['units']):
   expected=([.01,-.02][j//2]*(1+u['scale_ppm']*1e-6)+u['bias_rad_s'])*(1-math.exp(-1/u['time_constant_s']))
   self.assertAlmostEqual(m.values[j],expected,places=14)
 def test_each_selection_and_failure_has_no_automatic_fallback(self):
  for shaft in (0,1):
   for trun in (0,1):
    for failed in range(4):
     m=GyromotorAssembly(motors());m.set_hardware(0,selection=[shaft,trun],failed=[i==failed for i in range(4)])
     for i in range(4):o=m.measure(i*.02,[.1,.2])
     self.assertEqual(o['ready'],failed not in (shaft,2+trun));self.assertEqual(o['selected_units'],[shaft,2+trun])
 def test_manual_switch_to_warm_backup_and_failed_repair(self):
  m=GyromotorAssembly(motors())
  for i in range(4):m.measure(i*.02,[.1,.2])
  m.set_hardware(.06,failed=[True,False,False,False]);self.assertFalse(m.measure(.08,[.1,.2])['ready'])
  m.set_hardware(.08,selection=[1,0]);self.assertTrue(m.measure(.1,[.1,.2])['ready'])
  m.set_hardware(.1,failed=[False]*4,selection=[0,0]);self.assertFalse(m.measure(.12,[.1,.2])['ready']);self.assertTrue(m.measure(.14,[.1,.2])['ready'])
 def test_power_cycle_clears_all_rates_and_restarts_spinup(self):
  m=GyromotorAssembly(motors())
  for i in range(4):m.measure(i*.02,[.1,.2])
  m.set_hardware(.06,powered=False);self.assertEqual(m.values,[0]*4);self.assertFalse(m.measure(.08,[.1,.2])['ready'])
  m.set_hardware(.08,powered=True);self.assertFalse(m.measure(.1,[.1,.2])['ready']);self.assertTrue(m.measure(.12,[.1,.2])['ready'])
 def test_invalid_selection_and_fault_update_are_transactional(self):
  m=GyromotorAssembly(motors());before=m.snapshot()
  for kw in [dict(selection=[True,0]),dict(selection=[0,2]),dict(powered=False,failed=[1]*4),dict(failed=[True]*3)]:
   with self.assertRaises(ValueError):m.set_hardware(0,**kw)
   self.assertEqual(m.snapshot(),before)
 def test_boresight_spin_is_unobservable_and_cannot_drive_pointing(self):
  c=electronics();c['gyromotors']=motors();e=TrackingElectronics(c);g=gimbal();g.angles=[30.,20.];b=los(30,20)
  for i in range(51):o=e.measure(i*.02,g,b,[x*.1 for x in b],True)
  self.assertLess(math.hypot(*o['measured_body_rate_rad_s']),1e-16)
 def test_selected_axis_bias_has_independent_pointing_projection(self):
  c=electronics();c['gyromotors']=motors();c['gyromotors']['units'][0]['bias_rad_s']=.01;e=TrackingElectronics(c);g=gimbal();g.angles=[0.,0.]
  for i in range(51):o=e.measure(i*.02,g,[0,0,1],[0,0,0],True)
  self.assertAlmostEqual(o['measured_body_rate_rad_s'][1],.01);self.assertEqual(o['measured_body_rate_rad_s'][0],0)
 def test_failed_selected_gyro_invalidates_antenna_until_manual_selection(self):
  c=configuration();c['tracking_electronics']['gyromotors']=motors();a=AntennaAcquisition(c);a.control.bind(state(auto=True))
  for i in range(10):good=a.update(i*.02,los(0),1000,True,body_rate=[0,0,0])
  self.assertTrue(good);a.electronics.set_hardware(.18,failed_gyromotors=[True,False,False,False]);self.assertFalse(a.update(.2,los(0),1000,True,body_rate=[0,0,0]))
  a.electronics.set_hardware(.2,gyro_selection=[1,0]);self.assertFalse(a.update(.22,los(0),1000,True,body_rate=[0,0,0]));a.update(.24,los(0),1000,True,body_rate=[0,0,0]);self.assertTrue(a.update(.26,los(0),1000,True,body_rate=[0,0,0]))
if __name__=='__main__':unittest.main()
