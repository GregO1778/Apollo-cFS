import unittest
from types import SimpleNamespace
from unittest.mock import Mock
from escape_tower_jettison import EscapeTowerJettison


class TurnaroundEpoch(unittest.TestCase):
    def setUp(self):
        self.controller = Mock(requested=False, released=False)
        self.controller.power.seconds = 46.
        self.controller.qualification.observe.return_value = True
        self.body = SimpleNamespace(name="CM_ESCAPE", impact=None, rigid=Mock(),
                                    position=[], velocity=[])
        self.air = Mock()
        self.air.air_state.return_value = (None, [1, 0, 0])

    def sample(self, seconds):
        self.body.seconds = seconds
        EscapeTowerJettison.observe_turnaround(self.controller, self.body, self.air, True, True)

    def test_subnanosecond_lag(self):
        self.sample(45.999999999739096)
        self.assertEqual(self.controller.qualification.observe.call_args.args[0], 46.)
        self.controller.command.assert_called_once_with(46., "simulated_crew")

    def test_stale(self):
        with self.assertRaisesRegex(ValueError, "Stale"):
            self.sample(46.-2e-9)
        self.controller.qualification.observe.assert_not_called()
        self.controller.command.assert_not_called()

    def test_newer(self):
        self.sample(46.01)
        self.controller.command.assert_called_once_with(46.01, "simulated_crew")

    def test_unqualified(self):
        self.controller.qualification.observe.return_value = False
        self.sample(46.-1e-10)
        self.controller.command.assert_not_called()
