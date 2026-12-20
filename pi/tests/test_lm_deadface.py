import copy,unittest
from tests.test_lm_staging import configuration
from tests.test_propulsion_separation import fixture,state
from lunar_environment import LunarEnvironment

class DeadfaceTests(unittest.TestCase):
    def model(self):
        c=fixture(2);c['staging_sequence']=configuration();return LunarEnvironment(c)
    def test_deadface_precedes_physical_cut_and_prevents_new_descent_commands(self):
        m=self.model();m.staging_command(True,True,False,False)
        self.assertTrue(m.staging_sequence.deadfaced)
        self.assertFalse(m.separated);self.assertTrue(m.radar.landing_available)
        self.assertFalse(m.radar.landing_powered)
        self.assertFalse(m.snapshot()['propulsion_attachment']['connected'])
        s=state(True);s['throttle']['positive']=100
        m.step(.02,0o777777,s)
        self.assertFalse(m.separated);self.assertEqual(m.descent_engine.burned,0)
        self.assertEqual(m.descent_engine.pulses,0);self.assertEqual(m.stage.fuel,2)
        self.assertTrue(all(not r['good'] for r in m.radar_samples() if r['selection'] in (4,5,6,7)))
        m.step(.02,0o777777,s)
        self.assertTrue(m.separated);self.assertEqual(m.stage_events[0]['seconds'],.03)
        self.assertFalse(m.radar.landing_available)

    def test_safe_or_unpowered_circuit_does_not_disconnect(self):
        m=self.model();m.staging_command(False,True,False,False)
        self.assertFalse(m.staging_sequence.deadfaced);self.assertTrue(m.radar.landing_powered)
        c=fixture(2);c['staging_sequence']=configuration()
        for v in c['staging_sequence']['channels'].values():v['powered']=False
        m=LunarEnvironment(c);m.staging_command(True,True,False,False)
        self.assertFalse(m.staging_sequence.deadfaced);self.assertTrue(m.radar.landing_powered)

    def test_failed_contact_does_not_change_power_state(self):
        m=self.model();before=copy.deepcopy(m.snapshot())
        with self.assertRaises(ValueError):m.staging_command(1,True,False,False)
        self.assertEqual(before,m.snapshot())

    def test_deadface_preserves_shutdown_tail_instead_of_deleting_impulse(self):
        m=self.model();m.step(.02,0o777777,state(True));burn=m.descent_engine.burned
        m.staging_command(True,True,False,False);m.step(.01,0o777777,state(True))
        self.assertGreater(m.descent_engine.burned,burn);self.assertGreater(m.descent_engine.force,0)
        self.assertFalse(m.descent_engine.requested_enabled);self.assertFalse(m.separated)

if __name__=='__main__':unittest.main()
