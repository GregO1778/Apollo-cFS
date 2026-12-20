import math
import unittest
from lunar_environment import LunarEnvironment,MU,RADIUS
from staging import ReleasedStage


class ReleasedStageTests(unittest.TestCase):
    def test_circular_orbit_energy_angular_momentum_and_phase(self):
        r=RADIUS+10000;speed=math.sqrt(MU/r)
        b=ReleasedStage('test',1000,[r,0,0],[0,speed,0],0,MU,RADIUS)
        for _ in range(1000):b.step(.02)
        norm=math.sqrt(sum(x*x for x in b.position))
        energy=sum(x*x for x in b.velocity)/2-MU/norm
        self.assertAlmostEqual(energy/(-MU/(2*r)),1,places=10)
        self.assertAlmostEqual((b.position[0]*b.velocity[1]-b.position[1]*b.velocity[0])/(r*speed),1,places=10)
        angle=speed/r*20
        self.assertAlmostEqual(b.position[0],r*math.cos(angle),delta=.01)
        self.assertAlmostEqual(b.position[1],r*math.sin(angle),delta=.01)
    def test_inert_release_continues_with_retained_body_and_snapshot_is_independent(self):
        m=LunarEnvironment({'attached_mass_kg':500})
        self.assertIsNone(m.snapshot()['released_body']);m.separate()
        for _ in range(50):m.step(.02,0o777777)
        s=m.snapshot()['released_body']
        self.assertEqual(s['mass_kg'],500)
        self.assertEqual(s['integration_steps'],50)
        for a,b in zip(s['position_m'],m.position):self.assertAlmostEqual(a,b)
        for a,b in zip(s['velocity_m_s'],m.velocity):self.assertAlmostEqual(a,b)
        s['position_m'][0]=999
        self.assertEqual(m.released_body.position[0],0)
    def test_surface_crossing_records_terminal_state(self):
        b=ReleasedStage('test',1000,[0,0,RADIUS+1],[0,0,-1000],0,MU,RADIUS)
        b.step(.02);s=b.snapshot()
        self.assertTrue(s['terminal']);self.assertLess(s['seconds'],.02)
        self.assertAlmostEqual(math.hypot(*b.position),RADIUS,places=8)
        self.assertLess(s['impact']['preimpact_velocity_m_s'][2],-1000)
        self.assertFalse(s['impact_dynamics_modeled'])
        before=b.snapshot();b.step(.02);self.assertEqual(b.snapshot(),before)
        for dt in (0,-1,.1,float('nan'),True):
            with self.assertRaises(ValueError):b.step(dt)

    def test_contact_time_matches_radial_quadratic(self):
        acceleration=MU/(RADIUS+1)**2
        expected=2/(1000+math.sqrt(1000**2+2*acceleration))
        b=ReleasedStage('test',10,[0,0,RADIUS+1],[0,0,-1000],7,MU,RADIUS)
        b.step(.02)
        self.assertAlmostEqual(b.seconds,7+expected,places=12)
        self.assertEqual(b.impact['seconds'],b.seconds)

    def test_flythrough_detected_with_both_endpoints_outside(self):
        b=ReleasedStage('fast',1,[-2,0,0],[200,0,0],0,.001,1)
        b.step(.02)
        self.assertTrue(b.snapshot()['terminal'])
        self.assertAlmostEqual(b.seconds,.005,places=8)
        self.assertAlmostEqual(b.position[0],-1,places=10)

    def test_tangent_contact_and_near_miss(self):
        b=ReleasedStage('tangent',1,[-2,1,0],[200,0,0],0,1e-20,1)
        b.step(.02);self.assertAlmostEqual(b.seconds,.01,places=10)
        self.assertIsNotNone(b.impact)
        miss=ReleasedStage('miss',1,[-2,1.000001,0],[200,0,0],0,1e-20,1)
        miss.step(.02);self.assertIsNone(miss.impact)

    def test_rotation_stops_at_contact_not_end_of_requested_slice(self):
        from rigid_body import RigidBody
        rotation=RigidBody([[2,0,0],[0,2,0],[0,0,2]],[1,0,0,0],[0,0,.2])
        b=ReleasedStage('rotating',1,[0,0,RADIUS+1],[0,0,-1000],0,MU,RADIUS,rotation)
        b.step(.02)
        self.assertAlmostEqual(b.rigid.attitude[0],math.cos(.1*b.seconds),places=12)
        self.assertAlmostEqual(b.rigid.attitude[3],math.sin(.1*b.seconds),places=12)
        self.assertEqual(b.impact['rigid_body_before_impact'],b.rigid.snapshot())

    def test_impact_snapshot_does_not_expose_mutable_state(self):
        b=ReleasedStage('test',1,[0,0,RADIUS+1],[0,0,-1000],0,MU,RADIUS)
        b.step(.02);s=b.snapshot();s['impact']['position_m'][0]=123
        self.assertEqual(b.impact['position_m'][0],0)

    def test_retained_ascent_continues_after_released_stage_impact(self):
        from ascent_acceptance import configuration
        c=configuration();c['altitude_m']=1
        c['attached_stage']['separation_impulse_body_n_s']=[0,0,1000]
        m=LunarEnvironment(c);m.separate()
        off=dict(channel30=0,channel11=0o20000)
        on=dict(channel30=0,channel11=0o10000)
        m.step(.02,0o777777,off)
        for _ in range(99):m.step(.02,0o777777,on)
        self.assertIsNotNone(m.released_body.impact)
        self.assertGreater(m.elapsed,m.released_body.seconds)
        self.assertTrue(m.engine);self.assertGreater(m.snapshot()['altitude_m'],1)
        before=m.released_body.snapshot()
        for _ in range(10):m.step(.02,0o777777,on)
        self.assertEqual(before,m.released_body.snapshot())
        self.assertGreater(m.pipa[2].total,0)

    def test_browser_controller_keeps_advancing_after_impact(self):
        import uuid
        from cfs_live import LiveCfs
        from test_cfs_live import FakeBridge
        from ascent_acceptance import configuration
        b=FakeBridge();controller=LiveCfs(lambda:b)
        def command(name,**kwargs):
            r=controller.command(dict(command=name,request_id=str(uuid.uuid4()),session_id=controller.session_id,revision=controller.revision,**kwargs))
            self.assertTrue(r['ok'],r.get('error'));return r['state']
        try:
            command('connect');b.states['LM']['state'].update(channel30=0,channel11=0o20000)
            command('vehicle',configuration=configuration(True));command('separate');command('step',seconds=.02)
            b.states['LM']['state']['channel11']=0o10000
            s=command('step',seconds=1)
            self.assertTrue(s['vehicle']['released_body']['terminal'])
            self.assertTrue(s['vehicle']['engine_on']);self.assertTrue(s['all_computers_paused'])
            self.assertIsNone(s['fault']);before=s['vehicle']['released_body']
            self.assertEqual(command('step',seconds=.02)['vehicle']['released_body'],before)
        finally:controller.close()


if __name__=='__main__':unittest.main()
