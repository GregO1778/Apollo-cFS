import unittest,copy
from sivb_lox_pressure import SivbLoxPressure,estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to

class PressureTests(unittest.TestCase):
    def test_regulator_expansion_conserves_finite_gas(self):
        c=estimate(1000);p=SivbLoxPressure(c);total=p.tank+p.bottle
        p.command(0o172,0);p.command(0o171,0)
        for i in range(1,501):p.advance(i*.02,1000-i)
        self.assertAlmostEqual(p.tank+p.bottle,total);self.assertGreater(p.tank,c['initial_tank_gas_kg'])
        self.assertAlmostEqual(p.pressure,c['regulator_pa']);self.assertLess(p.bottle,c['initial_bottle_gas_kg'])
    def test_closed_unpowered_failed_and_flight_off_inhibit_gas_transfer(self):
        for fault in ('closed','unpowered','failed','flight-off'):
            c=estimate(1000);p=SivbLoxPressure(c);p.command(0o172,0);p.command(0o171,0)
            if fault=='closed':p.command(0o152,0)
            if fault=='unpowered':p.config['powered']=False
            if fault=='failed':p.config['failed_shutoff']=True
            if fault=='flight-off':p.command(0o167,0)
            p.advance(.02,900);self.assertEqual(p.tank,c['initial_tank_gas_kg']);self.assertLess(p.pressure,c['regulator_pa'])
    def test_bottle_exhaustion_does_not_create_gas(self):
        c=estimate(1000);c['initial_bottle_gas_kg']=.001;p=SivbLoxPressure(c)
        p.command(0o172,0);p.command(0o171,0);p.advance(.02,0)
        self.assertEqual(p.bottle,0);self.assertAlmostEqual(p.tank,c['initial_tank_gas_kg']+.001)
        p.advance(.04,0);self.assertAlmostEqual(p.tank,c['initial_tank_gas_kg']+.001)
    def test_bad_epoch_inventory_is_atomic(self):
        p=SivbLoxPressure(estimate(1000));before=p.snapshot()
        for t,ox in ((-.02,1000),(.03,1000),(.02,1001),(.02,float('nan'))):
            with self.assertRaises(ValueError):p.advance(t,ox)
            self.assertEqual(p.snapshot(),before)
    def test_loss_of_feed_pressure_stops_thrust_and_reports_pressure_switch(self):
        c=bench_configuration();v=estimate(c['stages']['SIVB']['oxidizer_kg']);v['initial_ullage_m3']=.0001;v['initial_tank_gas_kg']=200000*.0001/(2077*180)
        c['stages']['SIVB']['lox_pressure']=v;p=SaturnPropulsion(c);s=p.stages['SIVB'];s['commands']=[True];s['starts']=1;s['cutoff_enabled']=True
        advance_to(p,2);self.assertFalse(s['lox_pressure'].feed_available);self.assertTrue(s['engine_out_sent'])
        self.assertTrue(s['commands'][0]);self.assertLess(s['fractions'][0],.01)
        p._command('SIVB',0o172);p._command('SIVB',0o171);advance_to(p,3)
        self.assertTrue(s['lox_pressure'].feed_available);self.assertFalse(s['engine_out_sent']);self.assertGreater(s['fractions'][0],.5)

if __name__=='__main__':unittest.main()
