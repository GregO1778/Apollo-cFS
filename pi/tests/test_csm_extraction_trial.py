import unittest
from csm_extraction_trial import settle,extract
from spacecraft_docking import configuration


class Vacuum:
    def acceleration(self,position):
        return [0.]*3


class ExtractionTests(unittest.TestCase):
    def setUp(self):
        body=dict(mass_kg=10000.,inertia_kg_m2=[[10000.,0.,0.],[0.,10000.,0.],[0.,0.,10000.]])
        self.state=dict(csm=body,carrier=body)
        self.end=dict(seconds=100.,used_kg=0.,rates=[[0.]*3,[0.]*3],attitudes=[[1.,0.,0.,0.]]*2,
                      positions=[[0.,0.,0.],[5.,0.,0.]],velocities=[[0.]*3,[0.]*3])
        self.joint=dict(configuration=configuration(),phase='hard_docked',stroke_m=.3,ring_latches=[True]*12)

    def test_full_second_before_release(self):
        for dt in (.02,.01):
            z=settle(self.state,self.joint,self.end,Vacuum(),dt)
            self.assertAlmostEqual(z['delay_s'],1.)
            self.assertEqual(z['positions'],self.end['positions'])

    def test_retract_velocity_needs_settling(self):
        self.end['velocities'][1]=[-.03,0.,0.]
        z=settle(self.state,self.joint,self.end,Vacuum(),.02)
        self.assertGreater(z['delay_s'],1.)
        self.assertLessEqual(z['speed_m_s'],.0002)
        self.assertLessEqual(z['gap_m'],.0002)
        self.assertAlmostEqual(sum(v[0] for v in z['velocities']),-.03)

    def test_reject_discontinuous_drogue(self):
        self.end['positions'][1][0]+=.1
        with self.assertRaisesRegex(ValueError,'discontinuity'):
            settle(self.state,self.joint,self.end,Vacuum(),.02)

    def test_reject_bad_impulse(self):
        for f in (-1.,.31,float('nan')):
            with self.assertRaises(ValueError):
                extract({}, {}, {},push=f)
