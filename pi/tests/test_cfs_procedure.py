import copy
from fractions import Fraction
import unittest
from cfs_procedure import run, validate
from original_cfs_client import TARGETS
from validate_original_cfs import RATES


class FakeBridge:
    def __init__(self):
        self.states = {n: {'computer': n, 'cycles': 0, 'scheduler_ticks': 0,
            'paused': 1, 'fault': 0, 'step_sequence': 0,
            'state': {'cycles': 0, 'value': 0}} for n in TARGETS}
        self.calls = []
        self.closed = False
        self.fail_input = False
        self.fail_pause = None
    def wait(self, predicate): assert predicate()
    def command(self, name, action, address=0, value=0):
        self.calls.append((name, action, address, value))
        s = self.states[name]
        if action == 'step':
            s['step_sequence'] = address
            cycles = RATES[name] * Fraction(address, 50)
            s['cycles'] = (cycles.numerator + cycles.denominator - 1) // cycles.denominator
            s['state']['cycles'] = s['cycles']
        elif action == 'input':
            if self.fail_input: raise ValueError('input failed')
            s['state']['value'] = value
        elif action == 'pause':
            if name == self.fail_pause: raise TimeoutError('pause unconfirmed')
            s['paused'] = 1
        return s
    def close(self): self.closed = True


def fixture():
    return {'name': 'input timing', 'duration': .04,
        'events': [{'at': .02, 'computer': 'LM', 'action': 'input', 'address': 13, 'value': 5}],
        'checks': [{'at': .02, 'computer': 'LM', 'path': ['state', 'value'], 'equals': 0},
                   {'at': .04, 'computer': 'LM', 'path': ['state', 'value'], 'equals': 5}]}


class ProcedureTests(unittest.TestCase):
    def test_barriers_and_check_before_same_time_input(self):
        b = FakeBridge(); result = run(fixture(), lambda: b)
        self.assertTrue(result['passed']); self.assertTrue(b.closed)
        self.assertEqual(len([x for x in b.calls if x[1] == 'step']), 8)
        self.assertEqual(result['last_completed_tick'], 2)
        self.assertFalse(result['full_mission_validated'])
    def test_failed_assertion_stops_before_later_input(self):
        p = fixture(); p['checks'][0]['equals'] = 7
        b = FakeBridge(); r = run(p, lambda: b)
        self.assertFalse(r['passed']); self.assertTrue(r['all_computers_paused'])
        self.assertEqual(r['last_completed_tick'], 1)
        self.assertFalse(any(c[1] == 'input' for c in b.calls))
    def test_input_failure_is_not_retried(self):
        b = FakeBridge(); b.fail_input = True
        r = run(fixture(), lambda: b)
        self.assertFalse(r['passed'])
        self.assertEqual(len([c for c in b.calls if c[1] == 'input']), 1)
    def test_cleanup_attempts_every_computer_and_cannot_pass_on_failure(self):
        b = FakeBridge(); b.fail_pause = 'LM'
        r = run(fixture(), lambda: b)
        self.assertFalse(r['passed']); self.assertFalse(r['all_computers_paused'])
        self.assertEqual([c[0] for c in b.calls if c[1] == 'pause'], TARGETS)
        self.assertTrue(b.closed)
    def test_invalid_inputs_rejected_before_bridge_creation(self):
        cases = []
        for key, value in [('at', .001), ('at', .04), ('action', 'resume'), ('value', True), ('computer', 'missing'), ('address', -1)]:
            p = fixture(); p['events'][0][key] = value; cases.append(p)
        p = fixture(); p['checks'] = []; cases.append(p)
        p = fixture(); p['duration'] = float('nan'); cases.append(p)
        for p in cases:
            with self.subTest(p=p), self.assertRaises(ValueError):
                run(p, lambda: self.fail('Bridge must not be opened'))
    def test_missing_telemetry_field_cannot_pass(self):
        p = fixture(); p['checks'][0]['path'] = ['nonexistent']
        b = FakeBridge(); r = run(p, lambda: b)
        self.assertFalse(r['passed']); self.assertTrue(r['all_computers_paused'])


if __name__ == '__main__': unittest.main()
