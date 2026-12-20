import copy,math,unittest
from sivb_start_preparation import SivbStartPreparation,engineering_configuration

class PreparationTests(unittest.TestCase):
    def propagate(self,p,seconds,acceleration,dt=.02):
        start=p.seconds
        for i in range(round(seconds/dt)):p.advance(start+(i+1)*dt,acceleration)
    def test_closed_valves_rejected_and_initial_start_consumes_charge(self):
        p=SivbStartPreparation(engineering_configuration());before=p.snapshot()
        with self.assertRaisesRegex(ValueError,'prevalves closed'):p.start()
        self.assertEqual(p.snapshot(),before)
        p.command(0o151,0);p.start();self.assertAlmostEqual(p.charge,.2)
        with self.assertRaisesRegex(ValueError,'not recharged'):p.start()
        self.assertEqual(p.starts,1)
    def test_coast_then_actual_preparation_required(self):
        p=SivbStartPreparation(engineering_configuration());p.command(0o151,0);p.start()
        p.command(0o42,0);p.command(0o153,0);self.propagate(p,600,0)
        with self.assertRaisesRegex(ValueError,'unsettled.*not chilled.*not recharged'):p.start()
        p.command(0o121,p.seconds);p.command(0o71,p.seconds);p.command(0o15,p.seconds)
        self.propagate(p,100,.003);p.start();self.assertEqual(p.starts,2)
        self.assertGreater(p.settled,.99);self.assertGreater(min(p.chill),.96)
    def test_settling_response_and_negative_acceleration(self):
        p=SivbStartPreparation(engineering_configuration());self.propagate(p,60,-.02)
        self.assertAlmostEqual(p.settled,math.exp(-1),places=12)
        x=p.settled;self.propagate(p,8,.002)
        self.assertAlmostEqual(p.settled,1+(x-1)*math.exp(-1),places=12)
    def test_step_refinement_and_chill_pumps_independent(self):
        results=[]
        for dt in (.02,.01):
            p=SivbStartPreparation(engineering_configuration());p.command(0o42,0);self.propagate(p,30,0,dt)
            self.assertEqual(p.chill[1],1);self.assertAlmostEqual(p.chill[0],math.exp(-.1),places=12)
            results.append(p.settled)
        self.assertAlmostEqual(*results,places=12)
    def test_bad_parameters_and_time_rejected_without_mutation(self):
        p=SivbStartPreparation(engineering_configuration());b=p.snapshot()
        for t,a in ((-.1,0),(.03,0),(.01,float('nan'))):
            with self.assertRaises(ValueError):p.advance(t,a)
            self.assertEqual(p.snapshot(),b)
        for key,value in [('minimum_charge',.1),('initial_charge',2),('settling_tau_s',0),('provenance','')]:
            c=engineering_configuration();c[key]=value
            with self.assertRaises(ValueError):SivbStartPreparation(c)

class PreparationIntegrationTests(unittest.TestCase):
    def make(self):
        from saturn_propulsion import SaturnPropulsion,bench_configuration
        c=bench_configuration();c['start_preparation']=engineering_configuration();p=SaturnPropulsion(c)
        p.stages['SIC']['attached']=False;p.stages['SII']['attached']=False;p.interstage_released=True
        p.released_mass=p.initial_mass-p.mass
        return p
    def test_original_selectors_gate_ignition_and_preserve_redundancy(self):
        p=self.make();p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o151))
        p.advance(168/2048000,0,9.)
        p.consume(dict(sequence=2,cycle=1,stage_mask=0o10000000,address=0o23))
        self.assertEqual(p.stages['SIVB']['starts'],1);self.assertEqual(p.start_preparation.starts,1)
        charge=p.start_preparation.charge
        p.advance(2*168/2048000,0,9.)
        p.consume(dict(sequence=3,cycle=2,stage_mask=0o10000000,address=0o23))
        self.assertEqual(p.start_preparation.charge,charge)
        self.assertNotIn('SIVB/151',p.unmodeled)
    def test_failed_start_preserves_fuel_and_does_not_command_thrust(self):
        p=self.make();before=p.stages['SIVB'].copy()
        with self.assertRaisesRegex(ValueError,'prevalves'):p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o23))
        self.assertEqual(p.stages['SIVB'],before);self.assertEqual(p.start_preparation.starts,0)
        self.assertIsNotNone(p.fault)
    def test_force_input_is_required_and_no_orbit_gravity_substitution(self):
        p=self.make();before=p.snapshot()
        with self.assertRaisesRegex(ValueError,'specific acceleration'):p.advance(.02)
        self.assertEqual(p.snapshot(),before)
        for i in range(3000):p.advance((i+1)*.02,0,0.)
        self.assertAlmostEqual(p.start_preparation.settled,math.exp(-1),places=12)
    def test_vehicle_delivers_specific_force_and_transactional_state(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['propulsion']['start_preparation']=engineering_configuration()
        p=SaturnFlight(c);p.ground_ignite();p.advance(.02);p.advance(.04)
        self.assertEqual(p.propulsion.start_preparation.seconds,.04)
        self.assertGreater(p.propulsion.start_preparation.acceleration,0.)
        snap=p.snapshot()
        with self.assertRaises(ValueError):p.advance(1.)
        self.assertEqual(p.snapshot(),snap)

class IgnitionDelayTests(unittest.TestCase):
    def test_delay_boundary_preserves_exact_start_impulse(self):
        from saturn_propulsion import SaturnPropulsion,bench_configuration
        for individual in (False,True):
            c=bench_configuration();s=c['stages']['SIVB'];s['ignition_delay_s']=.015
            if individual:s['engines']=[{k:s[k] for k in ('engine_thrust_n','engine_flow_kg_s','mixture_ratio','rise_s','fall_s')}]
            p=SaturnPropulsion(c);p.stages['SII']['attached']=False;p.interstage_released=True;p.released_mass=p.initial_mass-p.mass
            p._start('SIVB');p.advance(.02)
            expected=1000*(.005-.1*(1-math.exp(-.005/.1)))
            self.assertAlmostEqual(p.stages['SIVB']['impulse'],expected,places=10)
            event=next(e for e in p.events if e['kind']=='ignition_valve_open');self.assertEqual(event['seconds'],.015)
            self.assertAlmostEqual(p.mass+p.released_mass+p.stages['SIVB']['burned'],p.initial_mass,places=9)
    def test_cutoff_cancels_pending_start(self):
        from saturn_propulsion import SaturnPropulsion,bench_configuration
        c=bench_configuration();c['stages']['SIVB']['ignition_delay_s']=1.
        p=SaturnPropulsion(c);p.stages['SII']['attached']=False;p.interstage_released=True;p.released_mass=p.initial_mass-p.mass
        p._start('SIVB');p._stop('SIVB');p.advance(.02)
        self.assertEqual(p.stages['SIVB']['impulse'],0.);self.assertIsNone(p.stages['SIVB']['ignition_due'])
    def test_closing_prevalve_stops_commanded_engine(self):
        p=PreparationIntegrationTests().make();p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o151))
        p._start('SIVB');p.advance(168/2048000,0,9.)
        p.consume(dict(sequence=2,cycle=1,stage_mask=0o10000000,address=0o26))
        self.assertFalse(any(p.stages['SIVB']['commands']));self.assertEqual(p.events[-1]['kind'],'prevalve_shutdown')
