import unittest
from apollo17_calibration import profile
from lunar_environment import LunarEnvironment

class Apollo17CalibrationTests(unittest.TestCase):
    def test_reported_bias_reaches_sensor_pulses(self):
        config, evidence = profile('power_up_to_surface', 'system_activation')
        model = LunarEnvironment(config)
        for _ in range(100):
            model.step(.02, 0o777777)
        # Free fall has zero physical specific force: these are bias-only pulses.
        self.assertEqual(model.snapshot()['pipa_pulses'], [3, 3, 3])
        self.assertEqual(model.snapshot()['asa_pulses'], [64001, 63995, 64000])
        self.assertFalse(evidence['full_mission_validated'])
        self.assertNotIn('scale_error', config['pipa_calibration'])

    def test_flight_load_conversions(self):
        config, _ = profile('flight_load', 'flight_load')
        self.assertAlmostEqual(config['pipa_calibration']['scale_error'][0], -.000980)
        self.assertAlmostEqual(config['pipa_calibration']['bias_m_s2'][2], .016)
        self.assertAlmostEqual(config['asa_calibration']['bias_m_s2'][1], -.00212804305)

    def test_missing_measurements_not_zero_filled(self):
        for phase in ('post_landing', 'pre_lift_off', 'preflight_standard_deviation', 'unknown'):
            with self.assertRaises(ValueError):
                profile('flight_load', phase)

if __name__ == '__main__':
    unittest.main()
