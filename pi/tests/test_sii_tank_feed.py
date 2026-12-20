import unittest
from sii_tank_feed import SiiTankFeed,estimate
class TankFeedTests(unittest.TestCase):
    def step(self,m,n=1,fractions=None):
        for _ in range(n):m.advance(m.seconds+.02,m.fuel,[1.]*5 if fractions is None else fractions)
    def test_gas_is_drawn_from_finite_liquid_and_mass_balances(self):
        m=SiiTankFeed(estimate(100.));m.command(0o61,0);m.command(0o54,0);self.step(m,100)
        self.assertGreater(m.drawn,0)
        self.assertAlmostEqual(m.gas+m.vented,m.initial_gas+m.drawn)
        self.assertAlmostEqual(m.fuel+m.gas+m.vented,100.+m.initial_gas)
        self.assertLessEqual(m.pressure,m.config['regulator_pa']+1e-6)
    def test_high_vent_mode_changes_actual_relief(self):
        c=estimate(100.);c['initial_pressure_pa']=235000.
        low=SiiTankFeed(c);high=SiiTankFeed(c);high.command(0o61,0)
        self.step(low,100,[0.]*5);self.step(high,100,[0.]*5)
        self.assertGreater(low.vented,0);self.assertEqual(high.vented,0)
        self.assertLess(low.pressure,high.pressure)
    def test_chilldown_and_recirc_change_temperature_and_battery(self):
        m=SiiTankFeed(estimate(100.));self.step(m,100,[0.]*5)
        self.assertEqual(m.temperature,[20.]*5);self.assertGreater(m.electrical_used,0)
        self.assertFalse(m.feed_available(0));m.command(0o54,m.seconds);m.command(0o134,m.seconds)
        used=m.electrical_used;self.step(m,100,[0.]*5)
        self.assertGreater(m.temperature[0],20);self.assertEqual(m.electrical_used,used)
        for i in range(5):self.assertAlmostEqual((m.temperature[i]-20)*100,m.heat[i]-m.removed[i])
        self.assertAlmostEqual(m.battery+m.electrical_used,m.config['battery_j'])
    def test_failed_pump_and_closed_chilldown_overheat_feed(self):
        c=estimate(100.);c.update(failed_pumps=[0],failed_chilldown_closed=True,maximum_feed_temperature_k=20.01)
        m=SiiTankFeed(c);self.step(m,20,[0.]*5);m.command(0o54,m.seconds)
        self.assertFalse(m.feed_available(0));self.assertTrue(m.feed_available(1))
    def test_unpowered_commands_do_not_change_valves(self):
        c=estimate(100.);c['powered']=False;m=SiiTankFeed(c)
        for a in (0o61,0o54,0o134):m.command(a,0)
        self.assertFalse(m.high_vent);self.assertTrue(m.recirculation);self.assertTrue(m.chilldown)
        self.assertTrue(m.feed_available(0))
    def test_failed_vent_does_not_invent_mass_loss(self):
        c=estimate(100.);c.update(initial_pressure_pa=235000.,failed_vent_closed=True)
        m=SiiTankFeed(c);self.step(m,10,[0.]*5);self.assertEqual(m.vented,0)
    def test_real_engine_feed_and_mass_conservation(self):
        from saturn_propulsion import SaturnPropulsion,bench_configuration
        c=bench_configuration();c['stages']['SII']['tank_feed']=estimate(c['stages']['SII']['fuel_kg'])
        p=SaturnPropulsion(c);stage=p.stages['SII'];stage['commands']=[True]*5;stage['starts']=1
        p.advance(.02);self.assertEqual(stage['fractions'],[0.]*5)
        p._command('SII',0o54);p._command('SII',0o61)
        for i in range(2,102):p.advance(i*.02)
        self.assertGreater(stage['burned'],0);self.assertGreater(stage['tank_feed'].drawn,0)
        self.assertAlmostEqual(p.mass+p.external_consumed_mass+sum(s['burned'] for s in p.stages.values()),p.initial_mass)
    def test_vehicle_geometry_tracks_vented_dry_inventory(self):
        import json
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();q=estimate(c['propulsion']['stages']['SII']['fuel_kg']);q['initial_pressure_pa']=235000.;c['propulsion']['stages']['SII']['tank_feed']=q
        p=SaturnFlight(c);initial=p.propulsion.mass
        for _ in range(20):p.advance(p.seconds+.02)
        lost=p.propulsion.stages['SII']['tank_feed'].vented
        self.assertGreater(lost,0);self.assertAlmostEqual(p.properties['mass']+lost,initial)
        self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)
        state=json.loads(json.dumps(p.snapshot()));self.assertIn('tank_feed',state['propulsion'])
        self.assertNotIn('tank_feed',state['propulsion']['stages']['SII'])
    def test_separation_retains_the_actual_gas_inventory(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();q=estimate(c['propulsion']['stages']['SII']['fuel_kg']);q['initial_pressure_pa']=235000.;c['propulsion']['stages']['SII']['tank_feed']=q
        p=SaturnFlight(c);p.propulsion.stages['SIC']['separation_due']=.01;p.advance(.02)
        p.propulsion.stages['SII']['separation_due']=.03;p.advance(.04)
        self.assertEqual([b.name for b in p.bodies],['SIC','SII'])
        self.assertAlmostEqual(p.propulsion.mass+sum(b.mass for b in p.bodies)+p.propulsion.external_consumed_mass,p.propulsion.initial_mass)
        record=p.release_records[-1]['mechanics']
        for a,b in zip(record['linear_momentum_before'],record['linear_momentum_after']):self.assertAlmostEqual(a,b,places=6)
    def test_invalid_inventory_is_atomic(self):
        m=SiiTankFeed(estimate(100.));before=m.snapshot()
        with self.assertRaises(ValueError):m.advance(.02,101.,[0.]*5)
        self.assertEqual(m.snapshot(),before)
if __name__=='__main__':unittest.main()
