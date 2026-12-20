import unittest
from iu_cooling import IuCooling,estimate
class ThermostatTests(unittest.TestCase):
    def test_redundant_contacts_hysteresis_and_original_port(self):
        c=estimate();c['thermostats']=dict(on_c=20.002,off_c=20.001,faults=['healthy','open'],provenance='Analytic thermal test')
        p=IuCooling(c);p.advance(.02);rows=p.drain_inputs();self.assertEqual([(e['port'],e['bit'],e['level']) for e in rows],[(0o53,18,0),(0o53,19,0)])
        for _ in range(10):p.advance(p.seconds+.02)
        self.assertEqual(p.thermostats,[True,False]);self.assertEqual([e['level'] for e in p.drain_inputs()],[1]);self.assertEqual(p.drain_inputs(),[])
        p.command(0o145,p.seconds)
        for _ in range(20):p.advance(p.seconds+.02)
        self.assertEqual(p.thermostats,[False,False]);self.assertEqual([e['level'] for e in p.drain_inputs()],[0])
    def test_stuck_contact_and_power_loss(self):
        c=estimate();c['thermostats']=dict(on_c=22.,off_c=21.,faults=['closed','healthy'],provenance='Fault test')
        p=IuCooling(c);p.advance(.02);self.assertEqual(p.thermostats,[True,False])
        p.config['powered']=False;p.advance(.04);self.assertEqual(p.thermostats,[False,False])

    def test_original_assembled_discrete_mask_selects_both_contacts(self):
        from pathlib import Path
        from iu_cooling import THERMOSTAT_BITS
        source=(Path(__file__).resolve().parents[1]/'original/programs/AS512/LVDC-AS512.lst').read_text()
        row=next(r for r in source.splitlines() if 'AND     =O006' in r)
        self.assertIn('006000000',row)
        engine_mask=int('006000000',8)>>1
        self.assertEqual(sum(1<<b for b in THERMOSTAT_BITS),engine_mask)
        for bit in THERMOSTAT_BITS:self.assertTrue(engine_mask&(1<<bit))
        self.assertEqual(engine_mask&3,0)
