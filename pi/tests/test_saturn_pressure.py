import copy, math, unittest
from saturn_propulsion import SaturnPropulsion, bench_configuration
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from test_saturn_atmosphere import config as atmosphere


def propulsion(individual=False):
    c=bench_configuration()
    stage=c['stages']['SIC']
    stage['nozzle']=dict(exit_area_m2=.01,reference_pressure_pa=100000.)
    if individual:
        fields=('engine_thrust_n','engine_flow_kg_s','mixture_ratio','rise_s','fall_s')
        stage['engines']=[{k:stage[k] for k in fields} for _ in range(5)]
    return c


class PressureTests(unittest.TestCase):
    def test_reference_and_vacuum_impulse_with_identical_consumption(self):
        for individual in (False,True):
            sea=SaturnPropulsion(propulsion(individual));vac=SaturnPropulsion(propulsion(individual))
            sea.ground_ignite();vac.ground_ignite()
            for i in range(1,11):sea.advance(i*.02,100000);vac.advance(i*.02,0)
            a,b=sea.stages['SIC'],vac.stages['SIC']
            self.assertAlmostEqual(b['impulse'],2*a['impulse'])
            self.assertEqual(a['burned'],b['burned'])
            self.assertEqual(a['fuel'],b['fuel'])
            expected=5*1000*(.2-.1*(1-math.exp(-2)))
            self.assertAlmostEqual(a['impulse'],expected)

    def test_pressure_does_not_thrust_an_unlit_engine(self):
        p=SaturnPropulsion(propulsion(True));p.advance(.02,0)
        self.assertEqual(p.stages['SIC']['impulse'],0)

    def test_per_engine_override(self):
        c=propulsion(True);c['stages']['SIC']['engines'][0]['nozzle']=dict(exit_area_m2=.02,reference_pressure_pa=100000)
        p=SaturnPropulsion(c);p.ground_ignite();p.advance(.02,0)
        impulses=p.stages['SIC']['engine_impulse']
        self.assertAlmostEqual(impulses[0]/impulses[1],1.5)
        self.assertAlmostEqual(sum(impulses),p.stages['SIC']['impulse'])

    def test_missing_or_invalid_pressure_rejected_before_burn(self):
        for pressure in (None,-1,float('nan'),300000):
            p=SaturnPropulsion(propulsion());p.ground_ignite();before=p.snapshot()
            with self.assertRaises(ValueError):p.advance(.02,pressure)
            self.assertEqual(p.snapshot(),before)

    def test_pressure_profile_and_no_extrapolation(self):
        from saturn_atmosphere import SaturnAtmosphere
        c=atmosphere()
        for row,p in zip(c['profile'],(100000,0)):row['pressure_pa']=p
        a=SaturnAtmosphere(c)
        self.assertEqual(a.pressure([2e6,0,0]),50000)
        with self.assertRaises(ValueError):a.pressure([4e6,0,0])
        del c['profile'][1]['pressure_pa']
        with self.assertRaises(ValueError):SaturnAtmosphere(c)

    def test_integrated_pressure_changes_motion_and_sensor_delta_velocity(self):
        c=configuration();c['propulsion']=propulsion();c['atmosphere']=atmosphere()
        for row in c['atmosphere']['profile']:row.update(pressure_pa=0,density_kg_m3=0)
        a=SaturnFlight(c);bconfig=copy.deepcopy(c)
        for row in bconfig['atmosphere']['profile']:row['pressure_pa']=100000
        b=SaturnFlight(bconfig);a.ground_ignite();b.ground_ignite();a.advance(.02);b.advance(.02)
        self.assertAlmostEqual(a.specific_dv[0],2*b.specific_dv[0])
        self.assertGreater(a.velocity[0],b.velocity[0]);self.assertEqual(a.properties['mass'],b.properties['mass'])

    def test_no_pressure_profile_latches_integrated_fault_without_partial_burn(self):
        c=configuration();c['propulsion']=propulsion();p=SaturnFlight(c);p.ground_ignite()
        before=p.propulsion.snapshot()
        with self.assertRaisesRegex(ValueError,'Ambient pressure'):p.advance(.02)
        self.assertEqual(before,p.propulsion.snapshot());self.assertIsNotNone(p.fault)

    def test_empty_tank_ends_pressure_thrust(self):
        for individual in (False,True):
            c=propulsion(individual);c['stages']['SIC']['fuel_kg']=.001
            p=SaturnPropulsion(c);p.ground_ignite();p.advance(.02,0)
            before=p.stages['SIC']['impulse'];p.advance(.04,0)
            self.assertEqual(p.stages['SIC']['impulse'],before)
            self.assertEqual(p.stages['SIC']['fractions'],[0]*5)

if __name__=='__main__':unittest.main()
