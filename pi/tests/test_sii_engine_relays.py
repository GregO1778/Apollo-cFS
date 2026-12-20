import unittest,itertools
from sii_engine_relays import SiiEngineRelays,estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to
class SiiRelayTests(unittest.TestCase):
    def test_ready_bypass_allows_start_but_reset_does_not_stop_running_engine(self):
        c=estimate();c['engine_ready']=False;r=SiiEngineRelays(c);before=r.snapshot()
        with self.assertRaisesRegex(ValueError,'engine-ready'):r.command(0o34,0)
        self.assertEqual(r.snapshot(),before)
        r.command(0o156,0);r.command(0o34,.1);self.assertTrue(r.drive)
        r.command(0o14,.2);self.assertTrue(r.drive)
    def test_redundant_cutoffs_and_resets(self):
        for a,b in itertools.product((False,True),repeat=2):
            c=estimate();c['failed_open']=[n for n,v in (('cutoff1',a),('cutoff2',b)) if v]
            r=SiiEngineRelays(c);r.command(0o34,0);r.command(0o63,.1);r.command(0o104,.2)
            self.assertEqual(r.drive,a and b)
            r.command(0o43,.3);r.command(0o6,.4);r.command(0o7,.5);self.assertTrue(r.drive)
    def test_power_loss_requires_new_start(self):
        r=SiiEngineRelays(estimate());r.command(0o34,0);r.set_power(False,.1);r.set_power(True,.2)
        self.assertFalse(r.drive);r.command(0o7,.3);self.assertTrue(r.drive)
    def test_failed_primary_cutoff_does_not_bypass_physical_contacts(self):
        c=bench_configuration();r=estimate();r['failed_open']=['cutoff1'];c['stages']['SII']['engine_relays']=r
        p=SaturnPropulsion(c);s=p.stages['SII'];s['commands']=[True]*5;s['starts']=1
        s['relays'].command(0o34,0);advance_to(p,.2);p._command('SII',0o63)
        self.assertTrue(all(s['commands']));before=s['burned'];advance_to(p,.4);self.assertGreater(s['burned'],before)
        p._command('SII',0o104);self.assertFalse(any(s['commands']));advance_to(p,1);self.assertLess(max(s['fractions']),.01)
if __name__=='__main__':unittest.main()
