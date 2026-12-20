import copy,itertools,unittest
from lm_staging import LmStaging
from lunar_environment import LunarEnvironment
from test_lm_staging import configuration
from test_propulsion_separation import fixture,state

class StagingFailureTests(unittest.TestCase):
    def config(self,a=(),b=()):
        c=configuration()
        for name,failed in (('A',a),('B',b)):
            c['channels'][name]['failures']={k:k in failed for k in ('structural_release','deadface','cable_cut')}
        c['provenance']='Deterministic grouped actuator fault injection; not failure-rate calibration'
        return c
    def test_all_grouped_fault_combinations_and_redundancy(self):
        actions=('structural_release','deadface','cable_cut')
        for bits in itertools.product((False,True),repeat=6):
            with self.subTest(bits=bits):
                s=LmStaging(self.config([k for k,v in zip(actions,bits[:3]) if v],[k for k,v in zip(actions,bits[3:]) if v]))
                s.command(True,True,False,False)
                self.assertEqual(s.deadfaced,not(bits[1] and bits[4]))
                self.assertEqual(s.advance(.04),not(bits[0] and bits[3]) and not(bits[2] and bits[5]))
                self.assertIsNone(s.next_event());before=s.snapshot();s.advance(.04);self.assertEqual(s.snapshot(),before)
    def test_failed_fast_cut_waits_for_healthy_backup(self):
        c=fixture(0);c['staging_sequence']=self.config(('cable_cut',))
        m=LunarEnvironment(c);m.staging_command(True,True,False,False)
        m.step(.02,0o777777,state(False));m.step(.01,0o777777,state(False))
        self.assertFalse(m.separated);self.assertFalse(m.radar.landing_powered)
        m.step(.01,0o777777,state(False));self.assertTrue(m.separated)
        self.assertAlmostEqual(m.stage_events[0]['seconds'],.04)
    def test_failed_release_preserves_attached_inventory_and_no_false_impulse(self):
        for failure in ('structural_release','cable_cut'):
            c=fixture(0);c['staging_sequence']=self.config((failure,),(failure,))
            m=LunarEnvironment(c);m.staging_command(True,True,False,False)
            for _ in range(5):m.step(.02,0o777777,state(False))
            self.assertFalse(m.separated);self.assertFalse(m.propulsion_detached)
            self.assertIsNone(m.released_body);self.assertFalse(m.stage_events)
            self.assertFalse(any(m.pending_pipa_dv))
    def test_failed_deadface_does_not_fake_power_isolation(self):
        c=fixture(0);c['staging_sequence']=self.config(('deadface',),('deadface',))
        m=LunarEnvironment(c);m.staging_command(True,True,False,False)
        self.assertFalse(m.staging_sequence.deadfaced);self.assertTrue(m.radar.landing_powered)
        m.step(.02,0o777777,state(False));self.assertFalse(m.separated)
        m.step(.02,0o777777,state(False));self.assertTrue(m.separated);self.assertFalse(m.radar.landing_available)
    def test_invalid_fault_schema_is_rejected(self):
        for failure in ({},dict(deadface=True),dict(structural_release=False,deadface=1,cable_cut=False)):
            c=configuration();c['channels']['A']['failures']=failure
            with self.assertRaises(ValueError):LmStaging(c)

if __name__=='__main__':unittest.main()
