import unittest,math
from iu_cooling import IuCooling,estimate
class CoolingTests(unittest.TestCase):
    def test_finite_water_and_thermal_energy_balance(self):
        c=estimate();r=IuCooling(c);r.command(0o145,0)
        for i in range(1,101):r.advance(i*.02)
        self.assertGreater(r.vented,0);self.assertAlmostEqual(r.water+r.vented,c['water_kg'])
        self.assertAlmostEqual((r.temperature-c['initial_temperature_c'])*c['capacity_j_k'],r.input_j-r.removed_j)
        self.assertAlmostEqual(r.removed_j,r.vented*c['latent_heat_j_kg'])
        r.command(0o105,r.seconds);before=r.vented;r.advance(2.02);self.assertEqual(r.vented,before);self.assertGreater(r.temperature,c['setpoint_c'])
    def test_faults_and_supply_determine_actual_valve(self):
        for key in ('failed_closed','powered'):
            c=estimate();c[key]=key=='failed_closed';r=IuCooling(c);r.command(0o145,0);r.advance(.02);self.assertEqual(r.vented,0)
        c=estimate();c['failed_open']=True;r=IuCooling(c);r.command(0o105,0);r.advance(.02);self.assertGreater(r.vented,0)
    def test_exhaustion_trips_without_inventing_coolant(self):
        c=estimate();c.update(water_kg=1e-6,capacity_j_k=1.,maximum_temperature_c=21.);r=IuCooling(c);r.command(0o145,0)
        r.advance(.02);r.advance(.04);self.assertTrue(r.tripped);self.assertEqual(r.water,0);self.assertAlmostEqual(r.vented,c['water_kg'])
    def test_vehicle_mass_includes_water_loss(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['iu_cooling']=estimate();p=SaturnFlight(c);initial=p.propulsion.mass;p.iu_cooling.command(0o145,0)
        for _ in range(20):p.advance(p.seconds+.02)
        lost=p.iu_cooling.vented;self.assertGreater(lost,0);self.assertAlmostEqual(p.propulsion.mass+lost,initial)
        self.assertAlmostEqual(p.propulsion.snapshot()['consumed_mass_kg'],lost)
    def test_overtemperature_stops_guidance_transaction(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['iu_cooling']=estimate();c['iu_cooling'].update(capacity_j_k=1.,maximum_temperature_c=21.)
        p=SaturnFlight(c)
        with self.assertRaisesRegex(ValueError,'thermal'):p.advance(.02)
        self.assertEqual(p.seconds,0);self.assertTrue(p.fault)
    def test_invalid_epoch_is_atomic(self):
        r=IuCooling(estimate());before=r.snapshot()
        with self.assertRaises(ValueError):r.advance(float('nan'))
        self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()
