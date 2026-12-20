import unittest
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
from sivb_solid_ullage import estimate
from saturn_jettison import NAME

def vehicle():
    c=configuration();c['propulsion']['ullage_jettison']=dict(mass_kg=10.,supply_v=28.,capacitance_f=.01,charge_resistance_ohm=10.,leak_resistance_ohm=1000.,minimum_fire_energy_j=1.,release_delay_s=.007,provenance='Synthetic jettison circuit')
    c['geometry'][NAME]=dict(center_body_m=[5.,0.,0.],inertia_per_kg_m2=[[1.,0.,0.],[0.,2.,0.],[0.,0.,2.]])
    c['releases'][NAME]=dict(retained_impulse_body_ns=[0.,0.,0.],application_point_body_m=[5.,0.,0.])
    c['propulsion']['solid_ullage']=estimate()
    for i,r in enumerate(c['propulsion']['solid_ullage']['rockets']):
        r['fuel_kg']=.1;r['thrust_n']=2.;r['location_body_m']=[5.,0.,(-1 if i==0 else 1)*2.]
    return c

def advance(p,t):
    while p.seconds<t-1e-12:p.advance(min(t,p.seconds+.02))

class SolidIntegrationTests(unittest.TestCase):
    def test_actual_thrust_mass_depletion_and_jettison(self):
        p=SaturnFlight(vehicle());initial=p.properties['mass']
        p.propulsion._command('SIVB',0o164);p.propulsion._command('SIVB',0o144);advance(p,1)
        p.propulsion._command('SIVB',0o124);advance(p,1.1)
        self.assertGreater(p.force[0],0);self.assertLess(p.properties['mass'],initial)
        advance(p,5.5);self.assertAlmostEqual(p.propulsion.solid.burned,.2)
        p.propulsion._command('SIVB',0o32);advance(p,5.55)
        self.assertTrue(p.propulsion.jettison.released);self.assertEqual(len(p.bodies),1)
        self.assertAlmostEqual(p.bodies[0].mass,9.8)
        self.assertAlmostEqual(initial,p.properties['mass']+p.propulsion.released_mass+p.propulsion.solid.burned)
    def test_single_failed_rocket_generates_asymmetric_torque(self):
        c=vehicle();c['propulsion']['solid_ullage']['rockets'][0]['failed']=True;p=SaturnFlight(c)
        p.propulsion._command('SIVB',0o164);advance(p,1);p.propulsion._command('SIVB',0o124);advance(p,1.1)
        self.assertTrue(any(abs(v)>0 for v in p.torque));self.assertTrue(any(abs(v)>0 for v in p.body.rate))
    def test_live_rocket_release_fails_closed(self):
        p=SaturnFlight(vehicle());p.propulsion._command('SIVB',0o164);p.propulsion._command('SIVB',0o144);advance(p,1);p.propulsion._command('SIVB',0o124);advance(p,1.1)
        p.propulsion._command('SIVB',0o32)
        with self.assertRaisesRegex(ValueError,'Powered released'):advance(p,1.12)
        self.assertFalse(p.propulsion.jettison.released)
    def test_initial_propellant_cannot_exceed_pack_mass(self):
        c=vehicle();c['propulsion']['solid_ullage']['rockets'][0]['fuel_kg']=10.
        with self.assertRaisesRegex(ValueError,'included within'):SaturnFlight(c)
if __name__=='__main__':unittest.main()
