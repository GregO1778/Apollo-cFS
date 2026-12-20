import unittest
from sivb_solid_ullage import SolidUllage,estimate
class SolidTests(unittest.TestCase):
    def advance(self,p,t):
        while p.seconds<t-1e-12:p.advance(min(t,p.seconds+.02))
    def test_charge_fire_finite_burn_and_impulse(self):
        p=SolidUllage(estimate());p.command(0o164,0);self.advance(p,1);p.command(0o124,1);self.advance(p,6)
        self.assertFalse(p.active)
        for c,r in zip(p.config['rockets'],p.rockets):
            self.assertAlmostEqual(r['burned'],c['fuel_kg']);self.assertAlmostEqual(r['impulse'],c['thrust_n']*c['burn_s'],places=6)
        before=p.burned;p.command(0o124,6);self.advance(p,7);self.assertEqual(p.burned,before)
    def test_no_charge_failed_or_unpowered_does_not_ignite(self):
        for fault in ('no-charge','failed','unpowered'):
            c=estimate()
            for r in c['rockets']:
                if fault=='failed':r['failed']=True
                if fault=='unpowered':r['powered']=False
            p=SolidUllage(c)
            if fault!='no-charge':p.command(0o164,0)
            self.advance(p,1);p.command(0o124,1);self.advance(p,2);self.assertEqual(p.burned,0)
    def test_supply_loss_drops_charge_and_requires_new_command(self):
        p=SolidUllage(estimate());p.command(0o164,0);self.advance(p,1)
        circuit=p.rockets[0]['circuit'];voltage=circuit.voltage;p.config['rockets'][0]['powered']=False
        p.advance(1.02);self.assertFalse(circuit.charge);self.assertLess(circuit.voltage,voltage)
        p.config['rockets'][0]['powered']=True;p.advance(1.04);self.assertFalse(circuit.charge)
        p.command(0o164,1.04);self.assertTrue(circuit.charge)
    def test_single_failure_is_independent_and_live_jettison_rejected(self):
        c=estimate();c['rockets'][0]['failed']=True;p=SolidUllage(c);p.command(0o164,0);self.advance(p,1);p.command(0o124,1);self.advance(p,1.1)
        self.assertEqual(p.rockets[0]['impulse'],0);self.assertGreater(p.rockets[1]['impulse'],0)
        with self.assertRaises(ValueError):p.advance(1.12,attached=False)
if __name__=='__main__':unittest.main()
