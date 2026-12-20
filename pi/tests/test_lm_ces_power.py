import unittest
from lm_ces_sequence import LmCesSequence

class CesPowerTests(unittest.TestCase):
    def relay(self):
        return LmCesSequence(dict(powered=True,abort_delay_s=.1,provenance='Explicit estimated non-retentive timer',require_ags_engine_on=True))
    def test_interrupted_delay_requires_full_recovery_delay(self):
        r=self.relay();contact=0o77777 & ~0o10
        self.assertFalse(r.update(0,contact,True,True))
        r.set_power(False,.05)
        self.assertTrue(r.abort_latched)  # never restore descent thrust
        self.assertIsNone(r.deadline)
        self.assertFalse(r.update(2,contact,True,True))
        r.set_power(True,2)
        self.assertFalse(r.update(2,contact,True,True))
        self.assertFalse(r.update(2.09,contact,True,True))
        self.assertTrue(r.update(2.1,contact,True,True))
    def test_recovery_requires_contact_and_ags_permission(self):
        r=self.relay();contact=0o77777 & ~0o10
        r.update(0,contact,True,True);r.set_power(False,.01);r.set_power(True,1)
        self.assertFalse(r.update(1,0o77777,True,True));self.assertIsNone(r.deadline)
        self.assertFalse(r.update(2,contact,True,False));self.assertIsNone(r.deadline)
        self.assertFalse(r.update(3,contact,False,True));self.assertFalse(r.update(4,contact,False,True))
        self.assertTrue(r.update(4.01,contact,True,True))
    def test_fired_stage_is_not_reset_or_fired_twice(self):
        r=self.relay();contact=0o77777 & ~0o10
        r.update(0,contact,True,True);self.assertTrue(r.update(.1,contact,True,True))
        r.set_power(False,.2);self.assertFalse(r.update(.3,contact,True,True))
        r.set_power(True,.4);self.assertTrue(r.update(.5,contact,True,True))
        self.assertEqual(sum(e['event']=='ces_stage_fire' for e in r.events),1)
    def test_invalid_inputs_are_transactional(self):
        r=self.relay();r.update(1,0o77777,True);before=r.snapshot()
        for power,epoch in [(1,2),(False,.5),(False,float('nan'))]:
            with self.assertRaises(ValueError):r.set_power(power,epoch)
            self.assertEqual(r.snapshot(),before)
        with self.assertRaises(ValueError):r.update(.5,0o77777,True)
        self.assertEqual(r.snapshot(),before)

class CesPlantPowerTests(unittest.TestCase):
    def test_power_recovery_preserves_dps_shutdown_and_delays_physical_release(self):
        from lunar_environment import LunarEnvironment
        from test_lm_ces_staging import configuration
        from test_propulsion_separation import state
        m=LunarEnvironment(configuration());s=state();s['channel30']=0o10
        m.step(.02,0o777777,s);s['channel30']=0
        m.step(.02,0o777777,s);m.ces_power(False)
        for _ in range(10):m.step(.02,0o777777,s)
        self.assertFalse(m.engine);self.assertFalse(m.separated)
        self.assertFalse(m.staging_sequence.deadfaced)
        recovered=m.elapsed;m.ces_power(True)
        m.step(.02,0o777777,s);self.assertFalse(m.staging_sequence.deadfaced)
        for _ in range(5):m.step(.02,0o777777,s)
        self.assertTrue(m.separated)
        self.assertGreaterEqual(m.stage_events[0]['seconds'],recovered+.04)
        self.assertEqual(sum(e['event']=='ces_stage_fire' for e in m.ces_sequence.events),1)

if __name__=='__main__':unittest.main()
