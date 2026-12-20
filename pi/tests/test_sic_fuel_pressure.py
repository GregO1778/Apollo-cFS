import unittest
from sic_fuel_pressure import SicFuelPressure,estimate,PSI
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to
class FuelPressureTests(unittest.TestCase):
    def test_conservation_and_sequenced_valves_change_flow(self):
        a=SicFuelPressure(estimate(1000));b=SicFuelPressure(estimate(1000))
        for address in (0o2,0o55,0o35):a.command(address,0)
        for i in range(100):a.advance((i+1)*.02,1000-(i+1));b.advance((i+1)*.02,1000-(i+1))
        self.assertGreater(a.tank,b.tank)
        self.assertAlmostEqual(a.tank+a.bottle,a.config['tank_gas_kg']+a.config['bottle_gas_kg'])
    def test_pressure_switch_backup_and_unpowered_feed_loss(self):
        c=estimate(1000);c['powered']=False;r=SicFuelPressure(c)
        r.advance(.02,100);self.assertTrue(r.valves[4]);self.assertFalse(r.feed_available)
        self.assertEqual(r.bottle,c['bottle_gas_kg'])
    def test_physical_thrust_and_feedback_stop_after_supply_failure(self):
        c=bench_configuration();q=estimate(c['stages']['SIC']['fuel_kg']);q['powered']=False;c['stages']['SIC']['fuel_pressure']=q
        p=SaturnPropulsion(c);p.ground_ignite();p.stages['SIC']['cutoff_enabled']=True
        advance_to(p,20)
        self.assertFalse(p.stages['SIC']['fuel_pressure'].feed_available)
        self.assertTrue(p.stages['SIC']['engine_out_sent']);self.assertGreater(p.stages['SIC']['fuel'],0)
    def test_reject_invalid_input_without_state_change(self):
        r=SicFuelPressure(estimate(1000));before=r.snapshot()
        with self.assertRaises(ValueError):r.advance(.02,1001)
        self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()
