"""Independent matrix and pulse-budget checks; estimates are not flight measurements."""
import math,unittest
from reference_frames import AccelerometerCalibration,GyroscopeCalibration
from lunar_environment import LunarEnvironment
from apollo17_calibration import profile,gyro_profile

def orientation(x,y,z):
 cx,sx=math.cos(x),math.sin(x);cy,sy=math.cos(y),math.sin(y);cz,sz=math.cos(z),math.sin(z)
 # Explicit Rz Ry Rx matrix; no production quaternion operations used here.
 r=[[cz*cy,cz*sy*sx-sz*cx,cz*sy*cx+sz*sx],
    [sz*cy,sz*sy*sx+cz*cx,sz*sy*cx-cz*sx],[-sy,cy*sx,cy*cx]]
 cx,sx=math.cos(x/2),math.sin(x/2);cy,sy=math.cos(y/2),math.sin(y/2);cz,sz=math.cos(z/2),math.sin(z/2)
 q=[cz*cy*cx+sz*sy*sx,cz*cy*sx-sz*sy*cx,cz*sy*cx+sz*cy*sx,sz*cy*cx-cz*sy*sx]
 return q,r
class SensorEnvelope(unittest.TestCase):
 def test_noncommuting_mount_scale_and_bias_against_direction_cosines(self):
  for angles in ((.1,.2,.3),(-.7,.5,1.2),(1.1,-.8,-2.),(0,0,math.pi/2)):
   q,r=orientation(*angles)
   for signal in ((1.,2.,-3.),(-.02,.01,.07),(0.,0.,0.)):
    mounted=[sum(r[j][i]*signal[j] for j in range(3)) for i in range(3)]
    for cls,key,bias in ((AccelerometerCalibration,'bias_m_s2',[.0164,.0173,.016]),(GyroscopeCalibration,'bias_rad_s',[1e-6,-2e-6,0])):
     scales=[-.00098,-.00056,-.000469];sensor=cls(dict(sensor_to_parent=q,scale_error=scales,**{key:bias}))
     expected=[mounted[i]*(1+scales[i])+bias[i] for i in range(3)]
     for a,b in zip(sensor.measure(signal),expected):self.assertAlmostEqual(a,b,delta=3e-15)
 def test_reported_pgns_profiles_reach_physical_pipa_pulses(self):
  values={'flight_load':[.0164,.0173,.016],'power_up_to_surface':[.0159,.0169,.0166],
          'surface_power_up_to_lift_off':[.012,.0206,.016],'lift_off_through_rendezvous':[.0121,.0201,.016]}
  for phase,bias in values.items():
   config,_=profile(phase,'flight_load');m=LunarEnvironment(config)
   for _ in range(100):m.step(.02,0o777777)
   # Free-fall vehicle COM has zero proper force; bias alone drives PIPAs.
   for meter,b in zip(m.pipa,bias):
    expected=2*b/.01;self.assertLess(abs(meter.total-expected),1+1e-12)
    self.assertAlmostEqual(float((meter.total+meter.remainder)*meter.quantum),2*b,delta=2e-15)
 def test_all_reported_gyro_profiles_with_mount_reach_pulses(self):
  rates=[.03,-.02,.01];q,r=orientation(.3,-.2,.7)
  for phase in ('flight_load','system_activation','post_landing','pre_lift_off'):
   gyro,_=gyro_profile(phase);gyro.update(sensor_to_parent=q,scale_error=[.001,-.002,.003])
   model=LunarEnvironment(dict(body_rate_rad_s=rates,asa_gyro_calibration=gyro))
   for _ in range(100):model.step(.02,0o777777)
   mounted=[sum(r[j][i]*rates[j] for j in range(3)) for i in range(3)]
   for i,meter in enumerate(model.asa_gyro):
    expected=64000+2*((1+gyro['scale_error'][i])*mounted[i]+gyro['bias_rad_s'][i])*65536
    self.assertLess(abs(meter.total-expected),1+1e-9)
    self.assertAlmostEqual(float(meter.total+meter.remainder),expected,delta=2e-9)
if __name__=='__main__':unittest.main()
