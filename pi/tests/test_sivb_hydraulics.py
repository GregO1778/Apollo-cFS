import unittest,json
from sivb_hydraulics import SivbHydraulics,estimate
class SivbHydraulicTests(unittest.TestCase):
    def test_off_contact_removes_auxiliary_work_but_not_main_pump(self):
        c=estimate();c['initial_fraction']=0;a=SivbHydraulics(c);b=SivbHydraulics(c);b.command(0o74,0)
        a.advance(.02,0);b.advance(.02,0)
        self.assertGreater(a.energy,0);self.assertEqual(b.energy,0)
        b.advance(.04,1);self.assertGreater(b.energy,a.energy)
        b.command(0o174,.04);self.assertTrue(b.mode)
    def test_finite_battery_and_hydraulic_balance(self):
        c=estimate();c['battery_j']=1.;c['initial_fraction']=0;r=SivbHydraulics(c)
        r.advance(.02,0);self.assertEqual(r.battery,0);self.assertAlmostEqual(r.electrical_used_j,1)
        r.consume(.00001)
        self.assertAlmostEqual(r.energy,c['capacity_j']*c['initial_fraction']+r.input_j-r.used_j-r.lost_j)
        r.advance(.04,0);self.assertFalse(r.aux_running)
    def test_thermostat_hysteresis_and_power_failure(self):
        r=SivbHydraulics(estimate());r.advance(.02,0);self.assertTrue(r.aux_running)
        r.temperature=5;r.advance(.04,0);self.assertFalse(r.aux_running)
        r.temperature=-5;r.advance(.06,0);self.assertFalse(r.aux_running)
        r.temperature=-15;r.advance(.08,0);self.assertTrue(r.aux_running)
        r.config['powered']=False;r.advance(.1,0);self.assertFalse(r.aux_running);self.assertEqual(r.time_fraction(.02,.1),0)
    def test_real_gimbal_holds_on_exhaustion_then_moves_on_aux_supply(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['sivb_hydraulics']=estimate();c['sivb_hydraulics'].update(initial_fraction=0.,main_pump_failed=True);c['body_rate_rad_s']=[0,.01,0]
        p=SaturnFlight(c);p.sivb_hydraulics.command(0o74,0);p.advance(.02)
        self.assertEqual(p.engines['SIVB'][0]['pitch'].angle,0)
        p.sivb_hydraulics.command(0o174,.02);p.advance(.04)
        self.assertNotEqual(p.engines['SIVB'][0]['pitch'].angle,0);self.assertGreater(p.sivb_hydraulics.used_j,0)
        json.dumps(p.snapshot())
    def test_invalid_drive_and_overdraw_leave_state_unchanged(self):
        r=SivbHydraulics(estimate());before=r.snapshot()
        with self.assertRaises(ValueError):r.advance(.02,float('nan'))
        self.assertEqual(r.snapshot(),before)
        with self.assertRaises(ValueError):r.consume(100.)
        self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()
