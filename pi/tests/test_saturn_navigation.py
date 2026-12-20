import math,unittest
from reference_frames import multiply,inverse
from st124_geometry import St124Geometry
from saturn_navigation import IdealSaturnNavigation,FINE_PIO_WORDS
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration


def rotation(axis,a):
    q=[math.cos(a/2),0.,0.,0.];q[axis+1]=math.sin(a/2);return q


def navigation():
    return IdealSaturnNavigation(component='payload',offset_m=[1.,2.,3.],base_to_body=[1,0,0,0],
        platform_to_inertial=[1,0,0,0],encoder_signs=[1,1,1],encoder_zero_rad=[0,0,0],
        platform_to_counter=[[1,0,0],[0,1,0],[0,0,1]],
        initial_words=[0,0,0],phase_m_s=[[0,0],[0,0],[0,0]],provenance='Synthetic navigation test')


class NavigationTests(unittest.TestCase):
    def test_preflight_roll_uses_live_mount_and_preserves_zero_default(self):
        from saturn_navigation_acceptance import preflight_roll,navigation_configuration,plant_configuration
        self.assertIsNone(preflight_roll())
        c=plant_configuration();n=navigation_configuration()
        c['body_to_inertial']=rotation(0,math.radians(-12.))
        plant=SaturnFlight(c);nav=IdealSaturnNavigation(**n)
        nav.sample(plant,0,FINE_PIO_WORDS)
        self.assertAlmostEqual(preflight_roll(c,n),math.degrees(nav.angles[0]))
        self.assertGreater(abs(preflight_roll(c,n)),1.)

    def test_three_pivot_geometry_round_trip(self):
        g=St124Geometry([1,0,0,0],[1,0,0,0],[1,1,1],[0,0,0])
        for outer,inner,middle in ((.2,-.3,.4),(-2.,1.,-.7),(3.,-2.,.1)):
            chain=multiply(multiply(rotation(1,outer),rotation(0,middle)),rotation(2,inner))
            for a,b in zip(g.angles(inverse(chain)),(outer,inner,middle)):self.assertAlmostEqual(a,b,places=12)

    def test_mount_and_reference_cannot_be_omitted_or_conflated(self):
        mount=rotation(2,.7);platform=rotation(0,.1);body=multiply(platform,inverse(mount))
        g=St124Geometry(mount,platform,[-1,1,-1],[.1,.2,.3])
        for a,b in zip(g.angles(body),(.1,.2,.3)):self.assertAlmostEqual(a,b)
        with self.assertRaises(ValueError):St124Geometry([1,0,0,0],[1,0,0,0],[0,1,1],[0,0,0])

    def test_middle_pivot_limit(self):
        g=St124Geometry([1,0,0,0],[1,0,0,0],[1,1,1],[0,0,0])
        with self.assertRaises(ValueError):g.angles(rotation(0,math.radians(46)))

    def test_freefall_has_no_significant_specific_force(self):
        p=SaturnFlight(configuration());n=navigation()
        n.offset=[a-b for a,b in zip(p.properties['center'],p.geometry['payload']['center'])]
        n.sample(p,0,FINE_PIO_WORDS)
        for i in range(1,101):
            cycle=i*240;p.advance(cycle*168/2048000);n.sample(p,cycle,FINE_PIO_WORDS)
        self.assertLess(math.hypot(*n.specific_dv),1e-10)

    def test_powered_increment_tracks_rocket_equation_at_centered_mount(self):
        c=configuration();c['mu_m3_s2']=1e-20
        for x in c['geometry'].values():x['center_body_m']=[0,0,0]
        p=SaturnFlight(c);n=navigation();n.sample(p,0,FINE_PIO_WORDS);p.ground_ignite();m=p.properties['mass']
        for i in range(1,101):
            cycle=i*240;p.advance(cycle*168/2048000);n.sample(p,cycle,FINE_PIO_WORDS)
        self.assertAlmostEqual(n.specific_dv[0],1000*math.log(m/p.properties['mass']),delta=1e-7)
        self.assertGreater(n.counters.totals[0][0],0)

    def test_changed_mode_fault_rolls_back_and_blocks_publication(self):
        p=SaturnFlight(configuration());n=navigation();n.sample(p,0,FINE_PIO_WORDS)
        for i in range(1,103):
            cycle=i*240;p.advance(cycle*168/2048000);n.sample(p,cycle,FINE_PIO_WORDS)
        before=n.snapshot();cycle=103*240;p.advance(cycle*168/2048000)
        with self.assertRaises(ValueError):n.sample(p,cycle,(0,0))
        after=n.snapshot();self.assertTrue(after['fault']);after['fault']=None;self.assertEqual(after,before)
        with self.assertRaises(ValueError):n.sample(p,cycle,FINE_PIO_WORDS)

    def test_repeated_clock_faults(self):
        p=SaturnFlight(configuration());n=navigation();n.sample(p,0,FINE_PIO_WORDS)
        with self.assertRaises(ValueError):n.sample(p,0,FINE_PIO_WORDS)

    def test_original_halt_cannot_be_reported_as_healthy_execution(self):
        from saturn_navigation_acceptance import check_control_activity
        with self.assertRaisesRegex(ValueError,'LE50'):
            check_control_activity(dict(pc=30741946,cycles=9752381),[],9752381)

    def test_expected_halt_mode_does_not_accept_unrelated_failure_or_success(self):
        from unittest.mock import patch
        from saturn_navigation_acceptance import exercise
        with patch('saturn_navigation_acceptance._exercise',return_value={'passed':True}):
            with self.assertRaisesRegex(ValueError,'did not occur'):exercise(expected_halt=True)
        with patch('saturn_navigation_acceptance._exercise',side_effect=ValueError('sensor fault')):
            with self.assertRaisesRegex(ValueError,'sensor fault'):exercise(expected_halt=True)

    def test_clamp_and_stale_control_fail_closed(self):
        from saturn_navigation_acceptance import check_control_activity
        state=dict(pc=0,cycles=50000,as512_navigation=dict(mode_code24=0))
        with self.assertRaisesRegex(ValueError,'PIO172'):
            check_control_activity(state,[dict(address=0o172,cycle=50000)],50000)
        with self.assertRaisesRegex(ValueError,'stale'):
            check_control_activity(state,[],100)
        self.assertEqual(check_control_activity(state,[dict(address=0o152,cycle=49000)],100),49000)

    def test_read_only_original_navigation_telemetry(self):
        from original_runtime import Computer
        c=Computer('AS512');before=c.status();words=before['as512_navigation']
        bank=2*48+0o17*3+2
        self.assertEqual(words['resolver_operands'],[c.lib.cpu_memory(bank,a) for a in (0o300,0o340)])
        self.assertEqual(words['flight_mode_indicator'],c.lib.cpu_memory(bank,0o24))
        self.assertEqual(words['mode_code24'],c.lib.cpu_memory(bank,0o17))
        self.assertEqual(words['raw_accelerometers'],[c.lib.cpu_memory(2*48+0o13*3+2,a) for a in (0o57,0o60,0o61)])
        self.assertEqual(c.status(),before)

    def test_original_aps_failure_and_missing_observation_cannot_pass(self):
        from saturn_navigation_acceptance import check_control_activity
        state=dict(pc=0,cycles=50000,as512_navigation=dict(mode_code24=1<<13))
        with self.assertRaisesRegex(ValueError,'APS attitude-control'):check_control_activity(state,[],50000)
        state['as512_navigation']['mode_code24']=1<<12
        self.assertEqual(check_control_activity(state,[],50000),50000)
        del state['as512_navigation']['mode_code24']
        with self.assertRaisesRegex(ValueError,'missing'):check_control_activity(state,[],50000)


if __name__=='__main__':unittest.main()
