import unittest
from cm_saturn_control import CmSaturnControl,estimate
from saturn_flight import SaturnFlight
from test_saturn_aps import configuration
class CmControlTests(unittest.TestCase):
    def setup_link(self):
        c=estimate();c['crew_cmc']=True;p=CmSaturnControl(c);p.command(0o31,0)
        p.receiver.consume(dict(sequence=1,cycle=0,address=0o12,value=0o440))
        p.receiver.consume(dict(sequence=2,cycle=1,address=0o175,value=0o40000|64))
        return p
    def test_coast_rate_and_powered_guidance_interlocks(self):
        p=self.setup_link();e,r=p.signals([1,2,3],[0,0,0],True)
        self.assertEqual(e,[0,0,0]);self.assertLess(r[1],0);self.assertEqual(p.source,'CMC')
        self.assertEqual(p.signals([1,2,3],[0,0,0],False),([1.,2.,3.],[0.,0.,0.]))
        p.config['guidance_failed']=True;e,r=p.signals([1,2,3],[0,0,0],False);self.assertGreater(e[1],0)
    def test_each_interlock_restores_lvdc_without_resetting_receiver(self):
        for name in ('crew_cmc','connected'):
            p=self.setup_link();p.config[name]=False
            self.assertEqual(p.signals([1,2,3],[4,5,6],True),([1.,2.,3.],[4.,5.,6.]))
            self.assertEqual(p.receiver.counts,[0,-64,0])
        p=self.setup_link();p.command(0o51,1);self.assertEqual(p.signals([1,2,3],[4,5,6],True),([1.,2.,3.],[4.,5.,6.]))
    def test_physical_aps_impulse_rate_and_fuel(self):
        c=configuration();c['aps_control']['on_threshold_rad']=.001;c['aps_control']['off_threshold_rad']=.0005
        c['cm_control']=estimate();c['cm_control']['crew_cmc']=True;p=SaturnFlight(c)
        p.propulsion.stages['SIC']['separation_due']=.005;p.propulsion.stages['SII']['separation_due']=.01
        p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o31))
        for f in (dict(sequence=1,cycle=0,address=0o12,value=0o440),dict(sequence=2,cycle=1,address=0o175,value=0o40000|64)):p.consume_cm(f)
        for i in range(50):p.advance((i+1)*.02)
        self.assertGreater(p.body.rate[1],0);self.assertGreater(p.propulsion.ullage.burned,0);self.assertEqual(p.cm_control.source,'CMC')
        self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass)
        p.cm_control.config['connected']=False;p.advance(p.seconds+.02);self.assertEqual(p.cm_control.source,'LVDC')
    def test_missing_wire_fails_closed(self):
        c=configuration();c['cm_control']=estimate();p=SaturnFlight(c)
        with self.assertRaises(ValueError):p.consume_cm(dict(sequence=2,cycle=0,address=0o12,value=0o440))
        with self.assertRaises(ValueError):p.advance(.02)

    def test_din9_transitions_preserve_unrelated_original_inputs(self):
        from original_runtime import Computer
        c=Computer('AS512');p=self.setup_link()
        constant=c.lib.cpu_memory(2*48+0o17*3+2,0o236)
        self.assertEqual(constant,1<<10)
        c.command(dict(command='input_bit',channel=0o57,bit=25,level=1))
        for enabled in (True,False,True):
            p.config['crew_cmc']=enabled;p.signals([0,0,0],[0,0,0],True)
            rows=p.drain_inputs(0);self.assertEqual(len(rows),1)
            e=rows[0];c.command(dict(command='input_bit',channel=e['port'],bit=e['bit'],level=e['level']))
            word=c.command(dict(command='input_read',channel=0o57))['value']
            self.assertEqual(bool(word&constant),enabled);self.assertTrue(word&(1<<25))
            self.assertEqual(p.drain_inputs(0),[])
