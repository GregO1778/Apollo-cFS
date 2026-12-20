import unittest
from sii_control_routing import SiiControlRouting,estimate
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration
class RoutingTests(unittest.TestCase):
    def test_redundant_contacts_and_power(self):
        for failed,first,second in [('A',0o34,0o76),('B',0o76,0o34)]:
            c=estimate();c['failed_open']=[failed];p=SiiControlRouting(c)
            self.assertFalse(p.enabled);p.command(first,0);self.assertFalse(p.enabled)
            p.command(second,.1);self.assertTrue(p.enabled)
            p.config['powered']=False;self.assertFalse(p.enabled)
    def test_short_and_conflicting_failures(self):
        c=estimate();c['failed_closed']=['A'];self.assertTrue(SiiControlRouting(c).enabled)
        c['failed_open']=['A']
        with self.assertRaises(ValueError):SiiControlRouting(c)
    def test_invalid_boundary_is_atomic(self):
        p=SiiControlRouting(estimate());before=p.snapshot()
        for t in (-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):p.command(0o76,t)
            self.assertEqual(p.snapshot(),before)
        self.assertFalse(p.command(0o31,0))
    def test_contact_routes_actual_gimbal_and_power_loss_slews_to_neutral(self):
        c=configuration();c['sii_control_routing']=estimate();p=SaturnFlight(c)
        p.consume(dict(sequence=1,cycle=0,address=0o146,value=20));p.advance(.01)
        self.assertAlmostEqual(p.engines['SII'][1]['pitch'].angle,0,delta=1e-12)
        cycle=200;p.advance(cycle*168/2048000)
        p.consume_selector(dict(sequence=1,cycle=cycle,stage_mask=0o40000000,address=0o76))
        for _ in range(50):p.advance(p.seconds+.01)
        self.assertNotEqual(p.engines['SII'][1]['pitch'].angle,0)
        p.sii_control_routing.config['powered']=False
        for _ in range(100):p.advance(p.seconds+.01)
        self.assertAlmostEqual(p.engines['SII'][1]['pitch'].angle,0,delta=1e-12)
        self.assertIsNone(p.fault)

