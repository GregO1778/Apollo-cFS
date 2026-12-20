import copy
import unittest
from lm_staging import LmStaging
from lunar_environment import LunarEnvironment
from tests.test_propulsion_separation import fixture,state


def configuration():
    return dict(channels={'A':dict(powered=True,k3_delay_s=.015,k4_delay_s=.015),
                          'B':dict(powered=True,k3_delay_s=.020,k4_delay_s=.020)},
                provenance='AOH timing envelope endpoints; synthetic acceptance, not LM-12 calibration')


class LmStagingTests(unittest.TestCase):
    def test_two_sequential_delays_and_independent_channels(self):
        s=LmStaging(configuration());s.command(True,True,False,False)
        self.assertEqual(s.next_event(),.015);self.assertFalse(s.advance(.015))
        self.assertEqual(s.next_event(),.020);self.assertFalse(s.advance(.020))
        self.assertFalse(s.advance(.029));self.assertTrue(s.advance(.030))
        self.assertFalse(s.channels['B']['cut']);s.advance(.040);self.assertTrue(s.channels['B']['cut'])
        self.assertEqual([e['seconds'] for e in s.events],[0,0,.015,.020,.030,.040])

    def test_abort_arms_but_requires_actual_ces_contact(self):
        s=LmStaging(configuration());s.command(False,False,False,True)
        self.assertTrue(all(c['armed'] for c in s.channels.values()))
        self.assertIsNone(s.next_event());s.advance(1.)
        s.command(False,False,True,True);self.assertAlmostEqual(s.next_event(),1.015)
        self.assertEqual(s.events[0]['source'],'CES')

    def test_safe_and_unpowered_channels_do_not_fire(self):
        c=configuration();c['channels']['A']['powered']=False;s=LmStaging(c)
        s.command(False,True,False,False);self.assertIsNone(s.next_event())
        s.command(True,True,False,False);self.assertFalse(s.advance(.030))
        self.assertTrue(s.advance(.040));self.assertFalse(s.channels['A']['cut'])

    def test_invalid_contact_and_power_loss_are_atomic(self):
        s=LmStaging(configuration());s.command(True,True,False,False);before=s.snapshot()
        for contacts in ((False,False,False,False),(1,True,False,False)):
            with self.assertRaises(ValueError):s.command(*contacts)
            self.assertEqual(s.snapshot(),before)

    def test_exact_time_vehicle_release_and_sensor_impulse(self):
        c=fixture(0);c['staging_sequence']=configuration();m=LunarEnvironment(c)
        m.staging_command(True,True,False,False)
        a=m.step(.02,0o777777,state(False));self.assertFalse(m.separated)
        b=m.step(.02,0o777777,state(False));self.assertTrue(m.separated)
        self.assertEqual(m.stage_events[0]['seconds'],.03)
        self.assertEqual(m.stage_events[0]['command_source'],'EDS crew/CES contacts')
        self.assertGreater(sum(abs(x) for x in b['pipa']),0)
        self.assertFalse(m.radar.landing_available);self.assertTrue(m.propulsion_detached)
        self.assertAlmostEqual(m.released_body.seconds,.04)
        with self.assertRaises(ValueError):m.separate()
        with self.assertRaises(ValueError):m.staging_command(True,True,False,False)

    def test_failed_release_rolls_back_entire_split_slice(self):
        from unittest.mock import patch
        c=fixture(0);c['staging_sequence']=configuration();m=LunarEnvironment(c)
        m.staging_command(True,True,False,False);m.step(.02,0o777777,state(False));before=copy.deepcopy(m.snapshot())
        with patch('lunar_environment.ReleasedStage',side_effect=ValueError('Release product failed')):
            with self.assertRaises(ValueError):m.step(.02,0o777777,state(False))
        self.assertEqual(m.snapshot(),before)

    def test_boundary_release_impulse_is_delivered_next_slice(self):
        c=fixture(0);c['staging_sequence']=configuration();m=LunarEnvironment(c)
        m.staging_command(True,False,True,False)
        m.step(.015,0o777777,state(False));m.step(.015,0o777777,state(False))
        self.assertTrue(m.separated);self.assertTrue(any(m.pending_pipa_dv))
        s=m.step(.01,0o777777,state(False));self.assertTrue(any(s['pipa']))
        self.assertFalse(any(m.pending_pipa_dv))

    def test_retained_engine_handover_after_timed_separation(self):
        from tests.test_ascent_engine import engine_config
        c=fixture(0);c.update(staging_sequence=configuration(),ascent_engine=engine_config())
        m=LunarEnvironment(c);m.staging_command(True,True,False,False)
        m.step(.02,0o777777,state(False));m.step(.02,0o777777,state(False))
        self.assertTrue(m.propulsion_detached);self.assertTrue(m.ascent_engine.ready)
        fuel=m.fuel;m.step(.02,0o777777,state(True))
        self.assertGreater(m.ascent_engine.force,0);self.assertLess(m.fuel,fuel)
        self.assertEqual(m.stage.fuel,0);self.assertEqual(m.descent_engine.force,0)

    def test_configuration_validation(self):
        for delay in (True,.014,.021,float('nan')):
            c=configuration();c['channels']['A']['k3_delay_s']=delay
            with self.assertRaises(ValueError):LmStaging(c)
        with self.assertRaises(ValueError):LunarEnvironment({'staging_sequence':configuration()})

if __name__=='__main__':unittest.main()
