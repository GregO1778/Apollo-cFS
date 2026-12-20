import math,unittest
from cm_apparent_stars import apparent,circular_velocity
from cm_star_alignment import procedure


class ApparentStarsTests(unittest.TestCase):
    def test_aberration_has_correct_sign_and_unit_length(self):
        s=apparent([1.,0,0],[0,0,0])
        self.assertAlmostEqual(math.hypot(*s),1)
        self.assertLess(s[1],0);self.assertLess(s[2],0)
        self.assertAlmostEqual(s[1]/s[0],-.0000911652662)
        faster=apparent([1.,0,0],[0,30000.,0])
        self.assertGreater(faster[1],s[1])

    def test_circular_quarter_orbit_and_slew_schedule(self):
        r=6678166.;mu=3.986032e14;v=math.sqrt(mu/r);period=2*math.pi*math.sqrt(r**3/mu)
        velocity=circular_velocity(period/4,[0,0,r],[v,0,0],mu)
        self.assertAlmostEqual(velocity[0],0.,places=8);self.assertAlmostEqual(velocity[2],-v)
        p=procedure(sighting=lambda star,t:apparent(star,circular_velocity(t,[0,0,r],[v,0,0],mu)))
        self.assertGreater(p['duration'],100)
