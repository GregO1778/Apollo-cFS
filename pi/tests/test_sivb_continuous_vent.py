import copy,math,unittest
from sivb_continuous_vent import ContinuousVent
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration as vehicle

def configuration():
    return dict(thrust_curve=[[0.,100.],[10.,50.]],exhaust_velocity_m_s=500.,
                location_body_m=[0.,0.,0.],direction_body=[1.,0.,0.],provenance='Synthetic CVS test')

class VentTests(unittest.TestCase):
    def test_latched_valves_off_coils_and_close(self):
        p=ContinuousVent(configuration());p.command(0o12,0.);self.assertFalse(p.open)
        p.command(0o145,0.);self.assertTrue(p.open)
        p.command(0o113,0.);p.command(0o105,0.);self.assertTrue(p.open)
        self.assertAlmostEqual(p.advance(10.,100.),1.5)
        self.assertEqual(p.impulse,750.)
        p.command(0o131,10.);p.command(0o11,10.);self.assertFalse(p.open)
        self.assertEqual(p.advance(20.,100.),0.)
        p.command(0o12,20.);self.assertEqual(p.open_epoch,20.)

    def test_finite_inventory_and_knot_integral(self):
        p=ContinuousVent(configuration());p.command(0o12,0.);p.command(0o145,0.)
        self.assertEqual(p.advance(20.,.1),.1);self.assertEqual(p.impulse,50.)
        self.assertEqual(p.advance(30.,0.),0.)
        q=ContinuousVent(configuration());q.command(0o12,0.);q.command(0o145,0.)
        q.advance(20.,100.);self.assertEqual(q.impulse,1250.)

    def test_selector_commands_are_modeled_and_mass_accounted(self):
        c=bench_configuration();c['continuous_vent']=configuration();p=SaturnPropulsion(c)
        for seq,address in enumerate((0o12,0o145,0o113,0o105),1):
            at=seq*168/2048000;p.advance(at)
            p.consume(dict(sequence=seq,cycle=seq,stage_mask=0o10000000,address=address))
        p.advance(.02);s=p.snapshot();vent=s['continuous_vent']
        self.assertEqual(s['unmodeled_selector_functions'],{})
        self.assertGreater(vent['impulse_ns'],0.)
        self.assertAlmostEqual(p.initial_mass-p.mass,vent['vented_kg'],places=10)
        self.assertAlmostEqual(s['consumed_mass_kg'],vent['vented_kg'])

    def test_wrench_and_mass_reach_integrated_vehicle(self):
        c=vehicle();c['propulsion']['continuous_vent']=configuration()
        p=SaturnFlight(c);q=copy.deepcopy(p)
        p.propulsion.continuous_vent.command(0o12,0.);p.propulsion.continuous_vent.command(0o145,0.)
        p.advance(.02);q.advance(.02)
        self.assertGreater(p.specific_dv[0]-q.specific_dv[0],0.)
        self.assertLess(p.properties['mass'],q.properties['mass'])
        self.assertGreater(p.force[0]-q.force[0],99.)

    def test_invalid_configuration_and_clock(self):
        for key,val in [('exhaust_velocity_m_s',0.),('direction_body',[2,0,0]),('thrust_curve',[[1,1],[2,2]])]:
            c=configuration();c[key]=val
            with self.assertRaises(ValueError):ContinuousVent(c)
        p=ContinuousVent(configuration())
        with self.assertRaises(ValueError):p.command(0o12,1.)
        with self.assertRaises(ValueError):p.advance(1.,-1.)
