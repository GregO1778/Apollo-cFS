import math,unittest
from csm_sps_configuration import configuration,PITCH_BIAS,YAW_BIAS
from sps_engine import SpsEngine
from sps_tvc import RAD_PER_COUNT
from saturn_stage_control import engine_wrench

class SpsSourceGeometryTests(unittest.TestCase):
 def test_source_scaxis_signs_and_mechanical_bias(self):
  c=configuration();p=SpsEngine(c)
  for pitch,yaw in ((0,0),(100,-80),(-60,90)):
   pp=PITCH_BIAS+pitch*RAD_PER_COUNT;yy=YAW_BIAS+yaw*RAD_PER_COUNT
   actual=p.wrench(pp,yy,1)[0]
   expected=[math.cos(pp)*math.cos(yy),math.sin(yy),-math.sin(pp)*math.cos(yy)]
   for a,b in zip(actual,expected):self.assertAlmostEqual(a,b,places=14)
 def test_nominal_thrust_passes_estimated_com_and_positive_pitch_turns_negative(self):
  c=configuration();p=SpsEngine(c);out=p.step(.02,0o10000,True)
  self.assertLess(max(abs(x) for x in out['torque_body_nm']),1e-9)
  p.tvc.consume(0o12,0o2202);p.tvc.consume(0o172,10)
  out=p.step(.02,0o10000,True);self.assertLess(out['torque_body_nm'][1],0)
 def test_original_artemis_read_only_scaxis(self):
  p=SpsEngine(configuration());actual=p.wrench(PITCH_BIAS,YAW_BIAS,1)[0]
  # Read-only SCAXIS from original S40.2,3, zero trim, pinned Artemis072.
  for a,b in zip(actual,[.9991586655378342,.01657985895872116,.03751060366630554]):self.assertAlmostEqual(a,b,delta=3e-7)
 def test_invalid_bias_rejected_before_firing(self):
  for bias in ([float('nan'),0],[math.pi/2,0],[0]):
   c=configuration();c['gimbal_bias_rad']=bias
   with self.assertRaises(ValueError):SpsEngine(c)

if __name__=='__main__':unittest.main()
