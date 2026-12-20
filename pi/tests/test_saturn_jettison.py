import copy
import math
import unittest
from unittest.mock import patch
from saturn_jettison import UllageJettison, NAME
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from saturn_flight_acceptance import boundary


def circuit():
    return dict(mass_kg=10., supply_v=28., capacitance_f=.01,
                charge_resistance_ohm=10., leak_resistance_ohm=1000.,
                minimum_fire_energy_j=1., release_delay_s=.007,
                provenance='Synthetic RC jettison test; not flight calibration')


def vehicle():
    c=configuration();c['propulsion']['ullage_jettison']=circuit()
    c['geometry'][NAME]=dict(center_body_m=[5.,2.,0.], inertia_per_kg_m2=[[1.,0.,0.],[0.,2.,0.],[0.,0.,2.]])
    c['releases'][NAME]=dict(retained_impulse_body_ns=[0.,-3.,0.],application_point_body_m=[5.,2.,0.])
    return c


def advance(p,t):
    while p.seconds<t:p.advance(min(t,p.seconds+.02))


class JettisonTests(unittest.TestCase):
    def test_analytic_capacitor_charge_and_leak(self):
        p=UllageJettison(circuit());p.command(0o144);advance(p,.2)
        expected=p.ceiling*(1-math.exp(-.2/p.charge_tau))
        self.assertAlmostEqual(p.voltage,expected,places=12)
        p.command(0o134);advance(p,.3)
        self.assertAlmostEqual(p.voltage,expected*math.exp(-.1/p.leak_tau),places=12)
        self.assertIsNone(p.fired_at)

    def test_undercharged_fire_waits_for_physical_energy(self):
        p=UllageJettison(circuit());p.command(0o32);advance(p,.1)
        self.assertIsNone(p.fired_at);self.assertFalse(p.released)
        p.command(0o144)
        t=.1-p.charge_tau*math.log(1-p.threshold/p.ceiling)
        advance(p,t+.02)
        self.assertAlmostEqual(p.fired_at,t,places=12)
        self.assertAlmostEqual(p.delivered_energy_j,1.,places=11)
        self.assertTrue(p.released)

    def test_fire_reset_prevents_later_charging_from_firing(self):
        p=UllageJettison(circuit());p.command(0o32);p.command(0o53);p.command(0o144)
        advance(p,1.);self.assertIsNone(p.fired_at);self.assertGreater(p.voltage,p.threshold)

    def test_committed_firing_survives_resets_and_does_not_repeat(self):
        p=UllageJettison(circuit());p.command(0o144);advance(p,.2);p.command(0o32)
        fired=p.fired_at;p.command(0o134);p.command(0o53)
        advance(p,.3);p.command(0o144);p.command(0o32);advance(p,.5)
        self.assertEqual(p.fired_at,fired);self.assertEqual(p.mass,0.)

    def test_exact_mid_slice_release_and_momentum_conservation(self):
        p=SaturnFlight(vehicle());p.body.rate=[.01,.02,.03]
        # Exercise selector decoder and exact hardware times through the same
        # boundary function used by native and cFS acceptance.
        charge=dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o144)
        boundary(p,[],[charge],0)
        fire_cycle=2500;t=fire_cycle*168/2048000
        boundary(p,[],[dict(sequence=2,cycle=fire_cycle,stage_mask=0o10000000,address=0o32)],fire_cycle)
        advance(p,t+.02)
        self.assertEqual([b.name for b in p.bodies],[NAME])
        self.assertAlmostEqual(p.release_records[0]['seconds'],t+.007,places=12)
        self.assertEqual(p.bodies[0].mass,10.)
        self.assertAlmostEqual(p.propulsion.mass+p.propulsion.released_mass,p.propulsion.initial_mass)
        self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)
        r=p.release_records[0]['mechanics']
        for before,after in [('linear_momentum_before','linear_momentum_after'),('angular_momentum_about_original_com_before','angular_momentum_about_original_com_after')]:
            for a,b in zip(r[before],r[after]):self.assertAlmostEqual(a,b,delta=1e-7)
        self.assertNotIn('SIVB/144',p.propulsion.unmodeled)
        self.assertNotIn('SIVB/032',p.propulsion.unmodeled)

    def test_failed_separation_rolls_back_mass_circuit_and_motion(self):
        p=SaturnFlight(vehicle());p.propulsion.jettison.command(0o144);advance(p,.2)
        p.propulsion.jettison.command(0o32);before=p.snapshot()
        with patch('saturn_flight.ReleasedStage',side_effect=ValueError('Test release failure')):
            with self.assertRaises(ValueError):advance(p,.22)
        after=p.snapshot();self.assertTrue(after['fault']);after['fault']=None
        self.assertEqual(before,after)

    def test_transition_time_is_independent_of_integration_grid(self):
        results=[]
        for dt in (.02,.003,.0007):
            p=UllageJettison(circuit());p.command(0o144);p.command(0o32)
            while p.seconds<.2:p.advance(min(.2,p.seconds+dt))
            results.append(p.snapshot())
        for r in results[1:]:
            self.assertAlmostEqual(r['fired_at'],results[0]['fired_at'],places=12)
            self.assertAlmostEqual(r['release_due'],results[0]['release_due'],places=12)
            self.assertAlmostEqual(r['delivered_energy_j'],results[0]['delivered_energy_j'],places=12)
            self.assertTrue(r['released'])

    def test_charge_reset_does_not_magically_discharge_capacitor(self):
        p=UllageJettison(circuit());p.command(0o144);advance(p,.2)
        voltage=p.voltage;p.command(0o134)
        self.assertEqual(p.voltage,voltage)
        p.command(0o32);self.assertEqual(p.fired_at,.2)
        self.assertAlmostEqual(p.delivered_energy_j,.5*.01*voltage**2)

    def test_point_mass_runner_rejects_unimplemented_jettison_mechanics(self):
        from saturn_translation import SaturnTranslation,bench_translation
        with self.assertRaisesRegex(ValueError,'rigid SaturnFlight'):
            SaturnTranslation(vehicle()['propulsion'],bench_translation())

    def test_invalid_or_unreachable_electrical_parameters_rejected(self):
        for key,value in [('capacitance_f',0.),('supply_v',float('inf')),('supply_v',1e308),('minimum_fire_energy_j',100.),('provenance','')]:
            c=circuit();c[key]=value
            with self.assertRaises(ValueError):UllageJettison(c)

    def test_opt_in_requires_explicit_geometry_and_release_impulse(self):
        for key in ('geometry','releases'):
            c=vehicle();c[key].pop(NAME)
            with self.assertRaises(ValueError):SaturnFlight(c)


if __name__=='__main__':unittest.main()
