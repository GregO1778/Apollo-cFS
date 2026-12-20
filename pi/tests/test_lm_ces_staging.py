import copy,json,unittest
from pathlib import Path
from lunar_environment import LunarEnvironment
from test_propulsion_separation import fixture,state


def configuration():
    c=fixture();c['descent_engine']['response_s']=0
    c['staging_sequence']=json.loads(Path('scenarios/lm-timed-staging-bench.json').read_text())['staging_sequence']
    c['ces_sequence']=dict(powered=True,abort_delay_s=.04,provenance='Synthetic .04 s engineering estimate for boundary tests')
    return c

class CesStagingTests(unittest.TestCase):
    def test_abort_contact_shuts_dps_then_fires_without_external_ces_command(self):
        m=LunarEnvironment(configuration());s=state();s['channel30']=0o10
        m.step(.02,0o777777,s);self.assertGreater(m.descent_engine.force,0)
        s['channel30']=0
        m.step(.02,0o777777,s)
        self.assertFalse(m.engine);self.assertFalse(m.ces_sequence.fired)
        self.assertFalse(m.staging_sequence.deadfaced)
        m.step(.02,0o777777,s)
        self.assertTrue(m.ces_sequence.fired);self.assertTrue(m.staging_sequence.deadfaced)
        self.assertFalse(m.radar.landing_powered)
        for _ in range(2):m.step(.02,0o777777,s)
        self.assertTrue(m.separated);self.assertAlmostEqual(m.stage_events[0]['seconds'],.09)
        self.assertEqual(m.fuel,10)
        self.assertEqual(sum(e['event']=='ces_stage_fire' for e in m.ces_sequence.events),1)

    def test_power_loss_and_absent_abort_inhibit(self):
        for powered,contact in ((False,0),(True,0o10)):
            c=configuration();c['ces_sequence']['powered']=powered;m=LunarEnvironment(c);s=state(False);s['channel30']=contact
            for _ in range(10):m.step(.02,0o777777,s)
            self.assertFalse(m.separated);self.assertFalse(m.ces_sequence.fired)

    def test_shutdown_tail_blocks_fire_beyond_timer(self):
        c=configuration();c['descent_engine']['response_s']=.1;m=LunarEnvironment(c);s=state();s['channel30']=0o10
        m.step(.02,0o777777,s);s['channel30']=0
        for _ in range(10):m.step(.02,0o777777,s)
        self.assertFalse(m.ces_sequence.fired);self.assertFalse(m.separated)
        for _ in range(200):m.step(.02,0o777777,s)
        self.assertTrue(m.separated)

    def test_invalid_contact_is_transactional(self):
        m=LunarEnvironment(configuration());before=copy.deepcopy(m.snapshot());s=state();s['channel30']=None
        with self.assertRaises(ValueError):m.step(.02,0o777777,s)
        self.assertEqual(m.snapshot(),before)

if __name__=='__main__':unittest.main()
