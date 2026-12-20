import copy,itertools,unittest
from sivb_engine_relays import SivbEngineRelays,estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_propulsion_acceptance import advance_to
class EngineRelayTests(unittest.TestCase):
    def test_ready_reset_and_failed_bypass_are_physical_interlocks(self):
        for failed in (False,True):
            c=estimate();c['engine_ready']=False
            if failed:c['failed_open']=['ready_bypass']
            r=SivbEngineRelays(c);before=r.snapshot()
            with self.assertRaisesRegex(ValueError,'engine-ready'):r.command(0o23,0)
            self.assertEqual(before,r.snapshot());r.command(0o143,0)
            if failed:
                with self.assertRaisesRegex(ValueError,'engine-ready'):r.command(0o23,.1)
                self.assertFalse(r.drive)
            else:
                r.command(0o23,.1);r.command(0o163,.2);self.assertTrue(r.drive)
                r.command(0o143,.3);self.assertFalse(r.drive)
                r.command(0o23,.4);self.assertTrue(r.drive)
    def test_unpowered_ready_bypass_does_not_prepare_engine(self):
        c=estimate();c['engine_ready']=False;c['powered']=False
        r=SivbEngineRelays(c);r.command(0o143,0);r.set_power(True,.1)
        with self.assertRaisesRegex(ValueError,'engine-ready'):r.command(0o23,.2)
        self.assertFalse(r.drive)
    def test_both_mainstage_channels_failure_matrix_and_start_removal(self):
        for a,b in itertools.product((False,True),repeat=2):
            c=estimate();c['failed_open']=[n for n,v in (('mainstage1',a),('mainstage2',b)) if v]
            r=SivbEngineRelays(c);r.command(0o23,0);self.assertTrue(r.drive)
            r.command(0o163,.1);r.command(0o157,.2);r.command(0o135,.3)
            self.assertEqual(r.drive,not(a and b));r.command(0o21,.4);self.assertEqual(r.drive,not a)
    def test_each_cutoff_dominates_and_requires_both_resets(self):
        r=SivbEngineRelays(estimate());r.command(0o23,0);r.command(0o115,.1);r.command(0o54,.2)
        for address in (0o23,0o163,0o157):r.command(address,.3);self.assertFalse(r.drive)
        r.command(0o162,.4);self.assertFalse(r.drive);r.command(0o14,.5);self.assertTrue(r.drive)
    def test_supply_loss_drops_run_and_restore_does_not_restart(self):
        r=SivbEngineRelays(estimate());r.command(0o23,0);r.command(0o163,.1)
        r.set_power(False,.2);self.assertFalse(r.drive);r.command(0o23,.3)
        r.set_power(True,.4);self.assertFalse(r.drive);r.command(0o23,.5);self.assertTrue(r.drive)
    def test_stuck_cutoff_and_start_contacts(self):
        c=estimate();c['failed_closed']=['cutoff1'];r=SivbEngineRelays(c)
        for address in (0o23,0o162,0o163):r.command(address,0)
        self.assertFalse(r.drive)
        c=estimate();c['failed_closed']=['start'];r=SivbEngineRelays(c);self.assertTrue(r.drive)
        r.set_power(False,0);self.assertFalse(r.drive)
    def test_invalid_configuration_and_time_are_rejected(self):
        for key,value in (('failed_open',['alien']),('failed_closed',['start','start']),('powered',1)):
            c=estimate();c[key]=value
            with self.assertRaises(ValueError):SivbEngineRelays(c)
        r=SivbEngineRelays(estimate());before=r.snapshot()
        for epoch in (-1,float('nan'),True):
            with self.assertRaises(ValueError):r.command(0o23,epoch)
            self.assertEqual(r.snapshot(),before)
    def test_failed_open_cutoff_does_not_bypass_physical_relay(self):
        c=bench_configuration();c['stages']['SIVB']['engine_relays']=estimate()
        c['stages']['SIVB']['engine_relays']['failed_open']=['cutoff1']
        p=SaturnPropulsion(c);s=p.stages['SIVB'];s['commands']=[True];s['starts']=1
        s['relays'].command(0o23,0);advance_to(p,.2);p._command('SIVB',0o115)
        self.assertTrue(s['relays'].drive);self.assertTrue(s['commands'][0]);before=s['burned']
        advance_to(p,.4);self.assertGreater(s['burned'],before)
        p._command('SIVB',0o54);self.assertFalse(s['commands'][0]);self.assertFalse(s['relays'].drive)

    def test_relay_failure_actually_stops_thrust_and_reports_engine_out(self):
        c=bench_configuration();c['stages']['SIVB']['engine_relays']=estimate()
        p=SaturnPropulsion(c);s=p.stages['SIVB'];s['commands']=[True];s['starts']=1;s['cutoff_enabled']=True
        r=s['relays'];r.command(0o23,0);advance_to(p,.2);self.assertGreater(s['fractions'][0],.5)
        r.command(0o135,.2);advance_to(p,1.);self.assertTrue(s['engine_out_sent']);self.assertTrue(s['commands'][0])
        r.command(0o163,1.);advance_to(p,1.2);self.assertFalse(s['engine_out_sent']);self.assertGreater(s['fractions'][0],.5)
        self.assertIn('SIVB',p.snapshot()['engine_relays'])
if __name__=='__main__':unittest.main()
