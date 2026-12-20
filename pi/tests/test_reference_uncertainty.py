import itertools,math,unittest
from reference_uncertainty import rotating_to_inertial,sampling_bounds,combine_budget
I=[[1,0,0],[0,1,0],[0,0,1]]
class ReferenceUncertaintyTests(unittest.TestCase):
 def test_identity_transport_includes_position_error(self):
  r=rotating_to_inertial([10,20,30],[1,2,3],I,[0,0,.01])
  self.assertEqual(r['position_m'],[10,20,30]);self.assertEqual(r['velocity_m_s'],[1.2,2.1,3])
  self.assertFalse(r['model_error_budget_approved'])
 def test_rotated_box_extrema_match_all_64_corners(self):
  q=math.sqrt(.5);rot=[[q,-q,0],[q,q,0],[0,0,1]];p=[10,20,30];v=[1,2,3];w=[.01,-.02,.03]
  result=rotating_to_inertial(p,v,rot,w);pm=[0]*3;vm=[0]*3
  for signs in itertools.product((-1,1),repeat=6):
   dp=[x*s for x,s in zip(p,signs)];dv=[x*s for x,s in zip(v,signs[3:])]
   cross=[w[1]*dp[2]-w[2]*dp[1],w[2]*dp[0]-w[0]*dp[2],w[0]*dp[1]-w[1]*dp[0]]
   for i,row in enumerate(rot):
    pm[i]=max(pm[i],abs(sum(x*y for x,y in zip(row,dp))))
    vm[i]=max(vm[i],abs(sum(row[j]*(dv[j]+cross[j]) for j in range(3))))
  for actual,expected in zip(pm,result['position_m']):self.assertAlmostEqual(actual,expected)
  for actual,expected in zip(vm,result['velocity_m_s']):self.assertAlmostEqual(actual,expected)
 def test_rotation_changes_component_bounds(self):
  q=math.sqrt(.5);r=rotating_to_inertial([1,1,1],[0,0,0],[[q,-q,0],[q,q,0],[0,0,1]],[0,0,0])
  self.assertAlmostEqual(r['position_m'][0],math.sqrt(2));self.assertGreater(r['position_m'][0],1)
 def test_parabolic_interpolation_attains_position_bound(self):
  # x(t)=3t²; endpoints -1,+1 interpolate to 3, actual midpoint is zero.
  r=sampling_bounds(time_error_s=0,interpolation_gap_s=2,speed_bound_m_s=6,acceleration_bound_m_s2=6,jerk_bound_m_s3=0)
  self.assertEqual(r['position_interpolation_m'],3);self.assertEqual(r['velocity_interpolation_m_s'],0)
 def test_quadratic_velocity_attains_jerk_bound(self):
  r=sampling_bounds(time_error_s=.1,interpolation_gap_s=2,speed_bound_m_s=10,acceleration_bound_m_s2=6,jerk_bound_m_s3=6)
  self.assertEqual(r['velocity_interpolation_m_s'],3);self.assertAlmostEqual(r['position_epoch_m'],1.03)
 def test_missing_uncertainty_cannot_be_zero_or_infinite_default(self):
  base=dict(source=1,transcription=.1,frame=.2,timing=.3,numerical=.4,model=0,quantity='position_m',provenance='Independent declared synthetic bounds')
  r=combine_budget(**base);self.assertAlmostEqual(r['bound'],2);self.assertIsNone(r['historical_agreement_passed'])
  for value in (None,True,-1,float('nan'),float('inf')):
   with self.assertRaises(ValueError):combine_budget(**dict(base,source=value))
  with self.assertRaises(ValueError):combine_budget(**dict(base,provenance=''))
 def test_invalid_rotation_and_bounds_rejected(self):
  for r in ([[1,0,0],[0,1,0],[0,0,-1]],[[2,0,0],[0,1,0],[0,0,1]],[[1,0],[0,1]],[[True,0,0],[0,1,0],[0,0,1]]):
   with self.assertRaises(ValueError):rotating_to_inertial([1]*3,[1]*3,r,[0]*3)
  for b in ([1,2],[-1,1,1],[True,1,1],[float('nan'),1,1]):
   with self.assertRaises(ValueError):rotating_to_inertial(b,[1]*3,I,[0]*3)
 def test_rotational_transport_overflow_rejected(self):
  with self.assertRaises(ValueError):rotating_to_inertial([1e308]*3,[1]*3,I,[1e308]*3)
 def test_overflow_rejected(self):
  with self.assertRaises(ValueError):sampling_bounds(time_error_s=1e308,interpolation_gap_s=1,speed_bound_m_s=1e308,acceleration_bound_m_s2=1,jerk_bound_m_s3=1)
if __name__=='__main__':unittest.main()
