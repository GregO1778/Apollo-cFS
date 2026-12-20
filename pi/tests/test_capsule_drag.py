import unittest
from escape_recovery import EscapeRecovery, capsule_drag
from test_escape_recovery import recovery_configuration


class CapsuleTests(unittest.TestCase):
    def test_relative_velocity_and_area(self):
        self.assertEqual(capsule_drag([3., -4., 0.], 1., 2.), [-15., 20., 0.])
        self.assertEqual(capsule_drag([3., -4., 0.], 0., 2.), [0., 0., 0.])

    def test_no_default_fit(self):
        cfg = recovery_configuration()
        self.assertFalse(EscapeRecovery(cfg).snapshot()['body_drag_modeled'])
        cfg['capsule_drag_area_m2'] = 14.4
        self.assertTrue(EscapeRecovery(cfg).snapshot()['body_drag_modeled'])

    def test_invalid_area(self):
        for x in (-1, True, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                EscapeRecovery(dict(recovery_configuration(), capsule_drag_area_m2=x))
