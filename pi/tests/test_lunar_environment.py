import math
import unittest
from lunar_environment import LunarEnvironment,PulseMeter,MU,RADIUS,THRUST,ISP,G0
from original_fleet import OriginalFleet

class LunarModel(unittest.TestCase):
    def test_pulse_quantization_conserves_fractional_motion(self):
        meter=PulseMeter(.01)
        self.assertEqual(sum(meter.integrate(.003,.01) for _ in range(10)),3)
        self.assertEqual(sum(meter.integrate(-.003,.01) for _ in range(10)),-3)
        asa=PulseMeter(.0009525,32000)
        self.assertEqual(sum(asa.integrate(0,.001) for _ in range(20)),640)
    def test_free_fall_has_no_pipa_acceleration_but_asa_bias(self):
        m=LunarEnvironment({});s=m.step(.02,0o777777)
        self.assertEqual(s['pipa'],[0,0,0]);self.assertEqual(s['asa'],[640]*3)
        self.assertLess(m.velocity[2],0)
        self.assertAlmostEqual(m.velocity[2],-MU/(RADIUS+10000)**2*.02,places=8)
    def test_coast_conserves_energy(self):
        m=LunarEnvironment({});m.velocity=[1600,0,0]
        def energy():return sum(v*v for v in m.velocity)/2-MU/math.sqrt(sum(x*x for x in m.position))
        initial=energy()
        for _ in range(1000):m.step(.02,0o777777)
        self.assertLess(abs((energy()-initial)/initial),1e-10)
    def test_engine_active_low_inhibit_and_fuel_conservation(self):
        m=LunarEnvironment({'armed':True});fuel=m.fuel
        s=m.step(.02,0o777777&~0o2000)
        self.assertTrue(s['engine_on']);self.assertGreater(s['pipa'][2],0)
        self.assertAlmostEqual(fuel-m.fuel,THRUST/(ISP*G0)*.02)
        self.assertFalse(m.step(.02,0)['engine_on']);self.assertTrue(m.conflicting_commands)
        m=LunarEnvironment({'armed':True,'fuel_kg':.00001});m.step(.02,0o777777&~0o2000)
        self.assertEqual(m.fuel,0);self.assertFalse(m.step(.02,0o777777&~0o2000)['engine_on'])
    def test_model_configuration_and_surface_boundary_fail(self):
        for c in [{'armed':1},{'altitude_m':float('nan')},{'dry_mass_kg':0},{'unknown':3}]:
            with self.assertRaises(ValueError):LunarEnvironment(c)
        m=LunarEnvironment({'altitude_m':1,'vertical_m_s':-100})
        with self.assertRaisesRegex(ValueError,'Surface'):m.step(.02,0o777777)
    def test_original_fleet_receives_bias_and_preserves_other_computers(self):
        fleet=OriginalFleet()
        try:
            fleet.command({'command':'load'})
            fleet.command({'command':'connect_vehicle'})
            s=fleet.command({'command':'step','seconds':.02})
            self.assertEqual(s['vehicle']['asa_pulses'],[640]*3)
            self.assertEqual(s['computers']['Artemis072']['sensors']['pipa'],[0]*3)
            self.assertEqual(s['computers']['FP8']['input_ports'][12:15],[640*64]*3)
            self.assertTrue(s['vehicle']['radar_connected_to_agc'])
            self.assertEqual(s['computers']['Luminary210']['radar']['ready_mask'],0o360)
            self.assertEqual(s['computers']['Luminary210']['radar']['samples'][4:7],[12288]*3)
            before=fleet.command({'command':'state'})
            with self.assertRaises(ValueError):fleet.command({'command':'step','seconds':.001})
            self.assertEqual(fleet.command({'command':'state'}),before)
            with self.assertRaises(ValueError):fleet.command({'command':'connect_vehicle'})
        finally:fleet.close()

if __name__=='__main__':unittest.main()
