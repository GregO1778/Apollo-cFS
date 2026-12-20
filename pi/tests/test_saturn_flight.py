import copy,math,unittest
from unittest.mock import patch
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from saturn_propulsion import SaturnPropulsion
from reference_frames import rotate,multiply


def step(p,dt):p.advance(p.seconds+dt)


class SaturnFlightTests(unittest.TestCase):
    def test_clamp_zeroes_commands_at_exact_cycle_without_teleporting_actuators(self):
        from saturn_flight_acceptance import boundary
        p=SaturnFlight(configuration());p.ground_ignite()
        p.consume(dict(sequence=1,cycle=0,address=0o146,value=20))
        step(p,.01);before=p.snapshot()
        cycle=200
        boundary(p,[dict(sequence=2,cycle=cycle,address=0o172,value=(1<<26)-1)],[],cycle)
        after=p.snapshot();self.assertTrue(after['ladder']['clamped'])
        self.assertEqual(after['ladder']['clamp_cycle'],cycle)
        self.assertTrue(all(x['radians']==0. for x in after['ladder']['channels'].values()))
        self.assertIsNone(after['fault']);self.assertGreater(p.seconds,before['seconds'])
        self.assertTrue(any(abs(x)>0 for pair in after['actuators_rad']['SIC'] for x in pair))
        with self.assertRaisesRegex(ValueError,'release behavior'):
            p.consume(dict(sequence=3,cycle=cycle,address=0o146,value=1))
        with self.assertRaises(ValueError):p.advance(p.seconds+.01)

    def test_per_engine_impulse_tracks_center_cutoff(self):
        p=SaturnPropulsion(configuration()['propulsion']);p.ground_ignite()
        for _ in range(100):p.advance(p.seconds+.01)
        s=p.stages['SIC'];self.assertAlmostEqual(sum(s['engine_impulse']),s['impulse'])
        old=s['engine_impulse'][:];p._stop('SIC',center=True)
        for _ in range(100):p.advance(p.seconds+.01)
        now=p.stages['SIC'];self.assertLess(now['engine_impulse'][0]-old[0],(now['engine_impulse'][1]-old[1])/5)
        self.assertAlmostEqual(sum(now['engine_impulse']),now['impulse'],delta=1e-8)

    def test_longitudinal_thrust_mass_and_symmetric_rotation(self):
        p=SaturnFlight(configuration());p.ground_ignite();start=p.properties['mass']
        for _ in range(100):step(p,.01)
        self.assertGreater(p.velocity[0],0);self.assertLess(p.properties['mass'],start)
        self.assertEqual(p.body.rate,[0.,0.,0.]);self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)
        self.assertGreater(p.specific_dv[0],0)

    def test_ladder_gimbals_change_rotation_and_thrust_direction(self):
        p=SaturnFlight(configuration());p.ground_ignite()
        p.consume(dict(sequence=1,cycle=0,address=0o146,value=20))
        for _ in range(100):step(p,.01)
        self.assertLess(p.body.rate[1],0);self.assertNotEqual(p.velocity[2],0)
        self.assertGreater(abs(p.engines['SIC'][1]['pitch'].angle),0)

    def test_rigid_release_conserves_momentum_and_disconnects_mounts(self):
        p=SaturnFlight(configuration());p.body.rate=[.01,.02,.03]
        p.propulsion.stages['SIC']['separation_due']=.015
        step(p,.02);self.assertEqual(len(p.bodies),1);self.assertEqual(p.release_records[0]['seconds'],.015)
        r=p.release_records[0]['mechanics']
        for before,after in ((r['linear_momentum_before'],r['linear_momentum_after']),
                             (r['angular_momentum_about_original_com_before'],r['angular_momentum_about_original_com_after'])):
            for a,b in zip(before,after):self.assertAlmostEqual(a,b,delta=1e-7)
        self.assertAlmostEqual(p.bodies[0].seconds,.02)
        angles=p.snapshot()['actuators_rad']['SIC'];step(p,.02);self.assertEqual(p.snapshot()['actuators_rad']['SIC'],angles)

    def test_three_releases_and_upper_stage_ignition(self):
        p=SaturnFlight(configuration());p.propulsion.stages['SIC']['separation_due']=.01;step(p,.02)
        p.propulsion._start('SII');step(p,.02);self.assertGreater(p.propulsion.stages['SII']['impulse'],0)
        p.propulsion.interstage_due=p.seconds+.01;step(p,.02)
        p.propulsion._stop('SII');
        for _ in range(100):step(p,.02)
        p.propulsion.stages['SII']['separation_due']=p.seconds+.01;step(p,.02)
        p.propulsion._start('SIVB');step(p,.02)
        self.assertEqual([b.name for b in p.bodies],['SIC','SII_AFT','SII'])
        self.assertGreater(p.propulsion.stages['SIVB']['impulse'],0)
        self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)

    def test_failed_release_rolls_back_whole_interval(self):
        p=SaturnFlight(configuration());p.propulsion.stages['SIC']['separation_due']=.01;before=p.snapshot()
        with patch('saturn_flight.ReleasedStage',side_effect=ValueError('Release construction failed')):
            with self.assertRaises(ValueError):step(p,.02)
        after=p.snapshot();self.assertTrue(after['fault']);after['fault']=None;self.assertEqual(after,before)

    def test_selector_and_wire_faults_are_fail_stop(self):
        p=SaturnFlight(configuration());p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o175))
        self.assertEqual(p.fcc.bank,'1')
        with self.assertRaises(ValueError):p.consume(dict(sequence=2,cycle=0,address=0o146,value=0))
        with self.assertRaises(ValueError):step(p,.01)
        with self.assertRaises(ValueError):p.ground_ignite()

    def test_moving_com_preserves_retained_datum_in_unforced_coast(self):
        p=SaturnFlight(configuration());old=p.properties;position=p.position[:]
        masses=p._masses();masses['SIC_fuel']/=2;new=p._properties(masses);p._recenter(new)
        for i in range(3):self.assertAlmostEqual(p.position[i]-new['center'][i],position[i]-old['center'][i])

    def test_powered_translation_matches_independent_rocket_equation(self):
        config=configuration();config['mu_m3_s2']=1e-20
        for component in config['geometry'].values():component['center_body_m']=[0.,0.,0.]
        p=SaturnFlight(config);p.ground_ignite();p.propulsion.stages['SIC']['fractions']=[1.]*5
        initial=p.properties['mass']
        for _ in range(100):step(p,.01)
        # Five 1000 N engines each consume 1 kg/s. Constant exhaust speed
        # gives an independent closed-form result, not another model replay.
        expected=1000.*math.log(initial/(initial-5.))
        self.assertAlmostEqual(p.velocity[0],expected,delta=1e-9)
        self.assertAlmostEqual(p.specific_dv[0],expected,delta=1e-9)
        self.assertAlmostEqual(p.properties['mass'],initial-5.,delta=1e-8)

    def test_gimballed_solution_converges_with_time_step_refinement(self):
        results=[]
        for dt in (.02,.01,.005):
            p=SaturnFlight(configuration());p.ground_ignite()
            p.consume(dict(sequence=1,cycle=0,address=0o146,value=20))
            for _ in range(round(1/dt)):step(p,dt)
            results.append(p.body.attitude+p.body.rate+p.velocity)
        coarse=math.dist(results[0],results[1]);fine=math.dist(results[1],results[2])
        self.assertGreater(coarse,1e-9);self.assertLess(fine,.6*coarse)

    def test_upper_stage_restart_consumes_only_attached_propellant(self):
        p=SaturnFlight(configuration());p.propulsion.stages['SIC']['separation_due']=.01;step(p,.02)
        p.propulsion.stages['SII']['separation_due']=p.seconds+.01;step(p,.02)
        p.propulsion._start('SIVB')
        for _ in range(50):step(p,.02)
        p.propulsion._stop('SIVB')
        for _ in range(100):step(p,.02)
        detached=[b.snapshot() for b in p.bodies];before=p.propulsion.stages['SIVB']['burned']
        p.propulsion._start('SIVB')
        for _ in range(50):step(p,.02)
        self.assertEqual(p.propulsion.stages['SIVB']['starts'],2)
        self.assertGreater(p.propulsion.stages['SIVB']['burned'],before)
        for old,body in zip(detached,p.bodies):self.assertEqual(old['mass_kg'],body.mass)
        self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)

    def test_dynamics_and_release_are_covariant_under_inertial_rotation(self):
        config=configuration();config['body_rate_rad_s']=[.01,.02,.03]
        turned=copy.deepcopy(config);q=[math.cos(.3),0.,math.sin(.3),0.]
        for key in ('position_m','velocity_m_s'):turned[key]=rotate(q,config[key])
        turned['body_to_inertial']=multiply(q,config['body_to_inertial'])
        plants=[SaturnFlight(c) for c in (config,turned)]
        for p in plants:
            p.ground_ignite();p.consume(dict(sequence=1,cycle=0,address=0o146,value=20))
            p.propulsion.stages['SIC']['separation_due']=.065
            for _ in range(10):step(p,.01)
        a,b=plants
        for expected,actual in ((rotate(q,a.position),b.position),(rotate(q,a.velocity),b.velocity),
                                (multiply(q,a.body.attitude),b.body.attitude),
                                (rotate(q,a.bodies[0].position),b.bodies[0].position)):
            for x,y in zip(expected,actual):self.assertAlmostEqual(x,y,delta=2e-8)
        for x,y in zip(a.body.rate,b.body.rate):self.assertAlmostEqual(x,y,delta=1e-12)

    def test_rigid_instrument_state_preserved_by_mass_recentering(self):
        p=SaturnFlight(configuration());p.body.rate=[.01,.02,.03]
        before=p.point_state('payload',[1.,2.,3.])
        masses=p._masses();masses['SIC_fuel']/=2;p._recenter(p._properties(masses))
        after=p.point_state('payload',[1.,2.,3.])
        for key in ('position_m','velocity_m_s'):
            for a,b in zip(before[key],after[key]):self.assertAlmostEqual(a,b,delta=1e-9)
        self.assertNotEqual(after['velocity_m_s'],p.velocity)

    def test_detached_or_faulted_instrument_mount_is_not_published(self):
        p=SaturnFlight(configuration());p.propulsion.stages['SIC']['separation_due']=.01;step(p,.02)
        with self.assertRaises(ValueError):p.point_state('SIC_dry',[0,0,0])
        with self.assertRaises(ValueError):p.point_state('SIVB_fuel',[0,0,0])
        p.fault='Lost output'
        with self.assertRaises(ValueError):p.point_state('payload',[0,0,0])

if __name__=='__main__':unittest.main()
