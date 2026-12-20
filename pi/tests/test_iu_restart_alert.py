import unittest
from iu_restart_alert import IuRestartAlert
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration

def circuit():return dict(relay_powered=True,failed_open=False,failed_closed=False,connected=True,voltage_v=28.,minimum_v=18.,resistance_ohm=280.,provenance='Synthetic load and contact estimate; GFP172/005 command identity')

class RestartAlertTests(unittest.TestCase):
    def test_power_energy_on_off_and_low_voltage(self):
        p=IuRestartAlert(circuit());p.command(0o172,0);p.advance(.02)
        self.assertTrue(p.visible);self.assertAlmostEqual(p.power_w,2.8);self.assertAlmostEqual(p.energy_j,.056)
        energy=p.energy_j;p.command(0o5,.02);p.advance(.04);self.assertEqual(p.energy_j,energy);self.assertFalse(p.visible)
        c=circuit();c['voltage_v']=10.;p=IuRestartAlert(c);p.command(0o172,0);p.advance(.02)
        self.assertFalse(p.visible);self.assertGreater(p.energy_j,0.)

    def test_open_short_disconnect_supply_and_lost_command(self):
        for fault in ('failed_open','failed_closed','connected','relay_powered'):
            c=circuit();c[fault]=fault in ('failed_open','failed_closed');p=IuRestartAlert(c)
            p.command(0o172,0);self.assertEqual(p.visible,fault=='failed_closed')
        c=circuit();c['failed_closed']=True;p=IuRestartAlert(c);p.command(0o5,0);self.assertTrue(p.visible)
        c=circuit();c['relay_powered']=False;p=IuRestartAlert(c);p.command(0o172,0)
        p.config['relay_powered']=True;self.assertFalse(p.visible)

    def test_invalid_inputs_are_atomic_and_overflow_rejected(self):
        p=IuRestartAlert(circuit());before=p.snapshot()
        for t in (True,-1,.021,float('nan'),float('inf')):
            with self.assertRaises(ValueError):p.advance(t)
            self.assertEqual(p.snapshot(),before)
        for t in (True,.01,float('nan')):
            with self.assertRaises(ValueError):p.command(0o172,t)
            self.assertEqual(p.snapshot(),before)
        c=circuit();c['voltage_v']=1e300
        with self.assertRaises(ValueError):IuRestartAlert(c)
        c=circuit();c.update(failed_open=True,failed_closed=True)
        with self.assertRaises(ValueError):IuRestartAlert(c)

    def test_integrated_command_uses_exact_boundary_and_load(self):
        c=configuration();c['restart_alert']=circuit();p=SaturnFlight(c)
        p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o172));p.advance(.01)
        self.assertTrue(p.snapshot()['restart_alert']['lamp_visible'])
        self.assertAlmostEqual(p.restart_alert.energy_j,.028)
        cycle=200;p.advance(cycle*168/2048000)
        p.consume_selector(dict(sequence=2,cycle=cycle,stage_mask=0o40000000,address=0o5))
        energy=p.restart_alert.energy_j;p.advance(p.seconds+.01)
        self.assertEqual(p.restart_alert.energy_j,energy);self.assertFalse(p.restart_alert.visible)

if __name__=='__main__':unittest.main()

