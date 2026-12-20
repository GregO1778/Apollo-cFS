import unittest,math
from as512_surface_audit import height
from escape_deployed_vehicle import pivot_flow,lateral_increment

class SurfacePivot(unittest.TestCase):
 def test_sphere(self):
    self.assertAlmostEqual(height([3,4,0],6,6,[0,0,1]),-1)
 def test_axis(self):
    self.assertAlmostEqual(height([9,0,0],8,7,[1,0,0]),2)
 def test_normal(self):
    p=[4.8,0,4.8]
    n=[p[0]/64,0,p[2]/36]
    for h in [-.2,0,42]:
        x=[a+h*b/math.hypot(*n) for a,b in zip(p,n)]
        self.assertAlmostEqual(height(x,8,6,[0,0,1]),h)
 def test_invalid(self):
    for p in ([0,0,0],[math.nan,2,1],[1,2]):
        with self.assertRaises(ValueError):height(p,8,7,[0,0,1])
 def test_pivot(self):
    self.assertEqual(pivot_flow([3,1,0],[0,2,0],[2.104,0,0],[1,0,0],1),[3,1,-2])
 def test_lever(self):
    s=[dict(normal_body=[0,1,0],normal_force_model='linear_normal_flow',lever_body_m=[4,0,1],drag_area_m2=1)]
    self.assertEqual(lateral_increment([10,0,0],2,[0,0,1],[1,0,0],s,[2,0,0]),(-20,(20,-60)))
