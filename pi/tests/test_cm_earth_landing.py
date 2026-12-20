import copy
import math
import unittest
from cm_earth_landing import EarthLanding, configuration, FT, verify_source
from cm_entry_configuration import configuration as vehicle_config
from cm_entry_environment import estimated_configuration, density
from csm_rcs_vehicle import CsmRcsVehicle


class LandingTests(unittest.TestCase):
    def test_source_and_independent_sequence(self):
        self.assertEqual(verify_source()['printed_pages'], [5,7,8,57,58])
        e=EarthLanding(configuration())
        e.advance(0,25000*FT,True);self.assertEqual(e.events,[])
        self.assertEqual(e.advance(1,24000*FT,False),0.)
        self.assertEqual(e.advance(2,24000*FT,True),90.)
        e.advance(3,23700*FT,True)
        e.advance(4,23000*FT,True);self.assertAlmostEqual(e.area,130*FT**2)
        e.advance(14,22000*FT,True);self.assertAlmostEqual(e.area,228*FT**2)
        self.assertEqual(e.advance(20,10750*FT,True),40.)
        e.advance(22,10000*FT,True);self.assertAlmostEqual(e.area,3*200*FT**2*configuration()['cluster_efficiency'])
        e.advance(28,9000*FT,True);self.assertAlmostEqual(e.area,3*1000*FT**2*configuration()['cluster_efficiency'])
        e.advance(32,8500*FT,True);self.assertAlmostEqual(e.area,3*4200*FT**2*configuration()['cluster_efficiency'])
        self.assertEqual([x['seconds'] for x in e.events if x['name'].startswith('main_')],[21.,27.,31.])
        self.assertTrue(e.rcs_inhibited)
        self.assertEqual(e.released_mass,130.)

    def test_disarmed_and_missing_canopy(self):
        c=configuration();c['armed']=False;e=EarthLanding(c)
        e.advance(3,100,True);self.assertEqual(e.area,0.);self.assertFalse(e.rcs_inhibited)
        c['armed']=True;c['available_mains']=2;e=EarthLanding(c)
        e.advance(0,2000,True);e.advance(12,1900,True)
        self.assertAlmostEqual(e.area,2*4200*FT**2*configuration()['cluster_efficiency'])
        c['available_mains']=0;e=EarthLanding(c)
        e.advance(0,2000,True);e.advance(12,1900,True)
        self.assertEqual(e.area,0.)
        self.assertNotIn('main_full_open',[r['name'] for r in e.events])
        self.assertIn('main_deployment_failed',[r['name'] for r in e.events])

    def test_force_energy_and_terminal_speed_against_source_design_bound(self):
        e=EarthLanding(configuration());e.advance(0,2000,True);e.advance(12,1900,True)
        f=e.forces([10,0,0],1.225,[1,0,0,0],[0,0,0],[[7000,0,0],[0,4000,0],[0,0,4000]])
        self.assertLess(f['force_inertial_n'][0],0.)
        # Figure13: 13000 lb CM with three mains <=31.4 ft/s at sea level.
        speed=math.sqrt(2*(13000*.45359237)*9.80665/(density(0,7000)*e.area))
        self.assertLess(speed,31.4*FT)
        self.assertGreater(speed,8.)

    def test_terminal_contact_preserves_preimpact_state_and_no_false_water_dynamics(self):
        c=vehicle_config();c.pop('navigation');c['position_m']=[c['radius_m']+5,0,0]
        c['velocity_m_s']=[-20,0,0];c['entry_environment']=estimated_configuration()
        c['entry_environment']['rotation_rad_s']=[0,0,0]
        c['earth_landing']=configuration();c['earth_landing']['armed']=False
        p=CsmRcsVehicle(c)
        for _ in range(20):p.step(.02)
        s=p.earth_landing.impact
        self.assertIsNotNone(s);self.assertAlmostEqual(math.hypot(*s['position_m']),c['radius_m'],places=7)
        self.assertGreater(s['downward_speed_m_s'],20.);self.assertLess(s['seconds'],.3)
        self.assertFalse(s['water_response_modeled']);self.assertTrue(s['state_is_preimpact'])
        old=copy.deepcopy(s);fuel=p.rcs.fuel;p.step(.02)
        self.assertEqual(old,p.earth_landing.impact);self.assertEqual(fuel,p.rcs.fuel)

    def test_lumped_release_conserves_inventory_and_momentum_and_blocks_jets(self):
        c=vehicle_config();c.pop('navigation');c['position_m']=[0,0,-(c['radius_m']+7000)]
        c['velocity_m_s']=[0,0,100];c['entry_environment']=estimated_configuration();c['earth_landing']=configuration()
        p=CsmRcsVehicle(c);p.words[6]=5;p.step(.02)
        self.assertEqual(p.rcs.burned,0.);self.assertEqual(p.dry,5310.)
        release=p.released_landing_inventory[0]
        self.assertEqual(release['linear_momentum_kg_m_s'],[0,0,9000.])
        self.assertEqual(p.dry+release['mass_kg'],5400.)

    def test_invalid_inputs(self):
        c=configuration();c['available_mains']=4
        with self.assertRaises(ValueError):EarthLanding(c)
        c=vehicle_config();c['earth_landing']=configuration()
        with self.assertRaises(ValueError):CsmRcsVehicle(c)

