import copy,math,unittest
from saturn_mixture import MixtureControl

def configuration():
    return dict(initial='high',high=dict(engine_thrust_n=1000.,engine_flow_kg_s=10.,mixture_ratio=5.5),low=dict(engine_thrust_n=800.,engine_flow_kg_s=8.,mixture_ratio=4.8),transition_s=.5,provenance='Test fixture')

class MixtureTests(unittest.TestCase):
    def test_exact_transition_integral_and_refinement(self):
        results=[]
        for dt in (.02,.01,.005):
            m=MixtureControl(configuration());m.command(0o124,0.);total=0.
            for i in range(round(1/dt)):total+=m.advance((i+1)*dt)['engine_thrust_n']*dt
            self.assertAlmostEqual(m.low_fraction,1-math.exp(-2),places=14)
            results.append(total)
        expected=800.+200.*.5*(1-math.exp(-2))
        for value in results:self.assertAlmostEqual(value,expected,places=10)

    def test_redundancy_and_reverse_transition_preserve_state(self):
        m=MixtureControl(configuration());m.command(0o124,0);m.advance(.2);x=m.low_fraction
        m.command(0o133,.2);self.assertEqual(m.low_fraction,x)
        m.command(0o71,.2);m.advance(.4);self.assertAlmostEqual(m.low_fraction,x*math.exp(-.4))
        self.assertFalse(m.command(0o23,.4));self.assertEqual(m.mode,'high')

    def test_bad_time_configuration_and_no_external_mutation(self):
        c=configuration();m=MixtureControl(c);c['high']['mixture_ratio']=9
        self.assertEqual(m.operating_point()['mixture_ratio'],5.5)
        for t in (-1,float('nan'),float('inf'),True):
            with self.assertRaises(ValueError):m.advance(t)
        with self.assertRaises(ValueError):m.command(0o124,.1)
        for field in ('transition_s','initial','provenance'):
            c=configuration();c[field]=0
            with self.assertRaises(ValueError):MixtureControl(c)

if __name__=='__main__':unittest.main()

class MixturePropulsionTests(unittest.TestCase):
    def make(self):
        from saturn_propulsion import SaturnPropulsion,bench_configuration
        c=bench_configuration();c['stages']['SII']['mixture_control']=configuration()
        p=SaturnPropulsion(c);p.stages['SIC']['attached']=False
        # Retain mass conservation for isolated upper-stage test.
        p.released_mass=c['stages']['SIC']['dry_kg']+c['stages']['SIC']['fuel_kg']+c['stages']['SIC']['oxidizer_kg']
        p._start('SII');p.stages['SII']['fractions']=[1.]*5
        return p

    def test_selector_changes_tank_draw_and_impulse_with_refinement(self):
        values=[]
        for dt in (.02,.01,.005):
            p=self.make();p.consume(dict(sequence=1,cycle=0,stage_mask=0o4000000,address=0o124))
            for i in range(round(1/dt)):p.advance((i+1)*dt)
            s=p.stages['SII'];values.append((s['fuel'],s['oxidizer']))
            expected=5*(800.+200.*.5*(1-math.exp(-2)))
            self.assertAlmostEqual(s['impulse'],expected,places=9)
            self.assertAlmostEqual(p.mass+p.released_mass+s['burned'],p.initial_mass,places=9)
            self.assertEqual(p.snapshot()['mixture_controls']['SII']['mode'],'low')
            self.assertNotIn('SII/124',p.unmodeled)
        # Rational mixture split has second-order bounded-slice error.
        for axis in (0,1):
            self.assertLess(abs(values[1][axis]-values[2][axis]),abs(values[0][axis]-values[1][axis])/3.9)
            self.assertLess(abs(values[1][axis]-values[2][axis]),1e-5)

    def test_unknown_selector_and_config_preserved(self):
        p=self.make();before=copy.deepcopy(p.stages['SII']['config'])
        p.consume(dict(sequence=1,cycle=0,stage_mask=0o4000000,address=0o124));p.advance(.02)
        self.assertEqual(p.stages['SII']['config'],before)
        self.assertEqual(p.stages['SII']['config']['mixture_ratio'],2.)
        self.assertGreater(p.stages['SII']['mixture'].operating_point()['mixture_ratio'],4.8)

    def test_depletion_and_selector_fault_cannot_overdraw(self):
        p=self.make();s=p.stages['SII'];s['fuel']=.001
        p.initial_mass=p.mass+p.released_mass
        p.advance(.02)
        self.assertEqual(s['fuel'],0.);self.assertFalse(any(s['commands']))
        self.assertAlmostEqual(p.mass+p.released_mass+s['burned'],p.initial_mass,places=9)
        with self.assertRaises(ValueError):p.consume(dict(sequence=9,cycle=245,stage_mask=0o4000000,address=0o124))
        self.assertIsNotNone(p.fault)

class SivbMixtureTests(unittest.TestCase):
    def test_original_valve_commands_wait_for_pneumatic_power(self):
        from saturn_mixture import MixtureControl
        m=MixtureControl(configuration(),stage='SIVB');m.command(0o2,0)
        m.advance(100,powered=False);self.assertEqual(m.low_fraction,0.)
        m.advance(100.5,powered=True);self.assertAlmostEqual(m.low_fraction,1-math.exp(-1))
        m.command(0o117,100.5);x=m.low_fraction;m.command(0o55,100.5);m.advance(101,powered=True)
        self.assertAlmostEqual(m.low_fraction,x*math.exp(-1))
    def test_stage_address_isolation_and_physical_tank_ratio(self):
        from saturn_propulsion import SaturnPropulsion,bench_configuration
        c=bench_configuration();c['stages']['SIVB']['mixture_control']=configuration();p=SaturnPropulsion(c)
        s=p.stages['SIVB'];p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o2));p.advance(.02)
        self.assertEqual(s['mixture'].low_fraction,0.)
        s=p.stages['SIVB'];s['commands']=[True];s['fractions']=[1.];p.advance(.04)
        self.assertGreater(s['mixture'].low_fraction,0.);self.assertGreater(s['burned'],0.)
        self.assertNotIn('SIVB/002',p.unmodeled)
        self.assertFalse(s['mixture'].command(0o124,.04))

class J2SourceFitTests(unittest.TestCase):
    def test_measured_impulses_and_flows_reproduced_without_trajectory_fit(self):
        from saturn_mission_estimate import configuration
        r=configuration(aps=True,mixture=True,start_preparation=True,j2_performance=True)
        s=r['vehicle_config']['propulsion']['stages']['SIVB'];e=s['engines'][0];a=r['sivb_performance_reference']['published']
        integral=2.5+e['rise_s']*math.expm1(-2.5/e['rise_s'])
        self.assertAlmostEqual(e['engine_thrust_n']*integral/4.4482216152605,a['start_integral_lbf_s'],places=7)
        self.assertAlmostEqual(e['engine_thrust_n']*e['fall_s']/4.4482216152605,a['cutoff_integral_lbf_s'],places=7)
        fuel=e['engine_flow_kg_s']/(1+e['mixture_ratio'])/.45359237
        self.assertAlmostEqual(fuel,79.96,places=10)
        self.assertAlmostEqual(fuel*e['mixture_ratio'],401.26,places=10)
        self.assertEqual(s['mixture_control']['initial'],'high');self.assertEqual(s['ignition_delay_s'],3.)
        sii=r['vehicle_config']['propulsion']['stages']['SII']
        self.assertAlmostEqual(1-math.exp(-(3.3-sii['ignition_delay_s'])/sii['rise_s']),.9)
