import math
import unittest
from gravity_field import GravityField
from saturn_mission_gravity import configuration
from saturn_mission_reference import frames


class MissionGravityTests(unittest.TestCase):
    def test_original_radial_coefficient_and_reference_radius(self):
        c=configuration();self.assertAlmostEqual(c['j2'],.0010823,places=12)
        self.assertEqual(c['reference_radius_m'],6378165.)
        self.assertEqual(c['axis_inertial'],frames()._local([0,0,1]))

    def test_pole_and_equator_in_rotated_mission_axes(self):
        c=configuration();mu=3.986032e14;r=6578165.;field=GravityField(mu,6378166.,c)
        # Independently evaluate the archived P.J form at equator and pole.
        for direction,coefficient in ((frames()._local([1,0,0]),1.),(c['axis_inertial'],-2.)):
            actual=field.acceleration([r*x for x in direction])
            expected=[-mu/r**2*(1+coefficient*.00162345*(6378165/r)**2)*x for x in direction]
            self.assertLess(math.dist(actual,expected),1e-12)
        monopole=GravityField(mu,6378166.)
        p=frames()._local([r,0,0])
        self.assertGreater(math.dist(field.acceleration(p),monopole.acceleration(p)),.01)
