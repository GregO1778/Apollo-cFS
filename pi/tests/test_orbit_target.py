import math
import unittest
from lunar_environment import LunarEnvironment, MU, RADIUS
from radar_geometry import OrbitTarget, rendezvous
from flight_radar import FT


class OrbitTargetTests(unittest.TestCase):
    def test_circular_orbit_and_repeat_observation(self):
        r=RADIUS+100000;v=math.sqrt(MU/r);omega=v/r
        target=OrbitTarget([0,0,r],[v,0,0],MU,RADIUS)
        p,w=target.advance_to(60)
        expected=[r*math.sin(omega*60),0,r*math.cos(omega*60)]
        for a,b in zip(p,expected):self.assertAlmostEqual(a,b,places=4)
        self.assertAlmostEqual(sum(x*x for x in w)/2-MU/math.sqrt(sum(x*x for x in p)),-MU/(2*r),places=6)
        snapshot=target.snapshot();target.advance_to(60)
        self.assertEqual(snapshot,target.snapshot())
        with self.assertRaises(ValueError):target.advance_to(59)
        self.assertEqual(snapshot,target.snapshot())

    def test_radar_uses_propagated_position_and_velocity(self):
        r=RADIUS+10000
        m=LunarEnvironment({'radar':{'target_position_m':[1000,0,r],
            'target_velocity_m_s':[0,0,0],'target_motion':'spherical_gravity'}})
        samples={s['selection']:s for s in m.radar.readings(m.position,m.velocity,m.attitude,RADIUS,10)}
        state=m.radar.snapshot()['target_state']
        echo=rendezvous(m.position,m.velocity,state['position_m'],state['velocity_m_s'])
        self.assertLess(state['velocity_m_s'][2],-15)
        self.assertTrue(samples[1]['good']);self.assertTrue(samples[2]['good'])
        self.assertEqual(samples[1]['word'],int(math.floor(echo['range_m']/(9.38*FT)+.5)))
        self.assertEqual(samples[2]['word'],int(math.floor(17000-echo['range_rate_m_s']/(.6278*FT)+.5)))

    def test_surface_failure_is_atomic_and_configuration_is_explicit(self):
        t=OrbitTarget([0,0,RADIUS+1],[0,0,-100],MU,RADIUS)
        before=t.snapshot()
        with self.assertRaisesRegex(ValueError,'Radar target propagation failed'):t.advance_to(.02)
        self.assertEqual(before,t.snapshot())
        for radar in ({'target_motion':'spherical_gravity'},
                      {'target_position_m':[0,0,RADIUS+1],'target_motion':'unknown'}):
            with self.assertRaises(ValueError):LunarEnvironment({'radar':radar})
        self.assertEqual(LunarEnvironment({'radar':{'target_position_m':[1000,0,RADIUS+10000]}}).radar.snapshot()['target_motion'],'prescribed constant velocity')

if __name__=='__main__':unittest.main()
