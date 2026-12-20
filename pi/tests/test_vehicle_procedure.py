import copy
import unittest
from unittest.mock import patch
from cfs_vehicle import run
from procedure_schedule import VehicleProcedure
from test_cfs_procedure import FakeBridge


def fixture():
    return {'name': 'vehicle crew input', 'duration': .04,
        'events': [{'at': 0, 'computer': 'CM', 'action': 'input', 'address': 13, 'value': 7}],
        'checks': [{'at': .02, 'computer': 'CM', 'path': ['state', 'value'], 'equals': 7}]}


def bridge():
    b = FakeBridge()
    b.states['LM']['state']['channel33'] = 0o77777
    b.states['AGS']['state'].update(ports=[0]*17, discrete_inputs=0o777777)
    return b


class VehicleProcedureTests(unittest.TestCase):
    def test_connected_run_applies_input_and_checks_result(self):
        b = bridge()
        with patch('cfs_vehicle.Bridge', return_value=b): r = run(.04, procedure=fixture())
        self.assertTrue(r['completed']); self.assertTrue(r['procedure']['passed'])
        self.assertEqual(len(r['trace']), 2)
        self.assertEqual(len(r['procedure']['events']), 1)
        self.assertFalse(r['full_mission_validated'])

    def test_assertion_failure_stops_vehicle_at_confirmed_barrier(self):
        b = bridge(); p = fixture(); p['checks'][0]['equals'] = 8
        with patch('cfs_vehicle.Bridge', return_value=b): r = run(.04, procedure=p)
        self.assertFalse(r['completed']); self.assertFalse(r['procedure']['passed'])
        self.assertTrue(r['all_computers_paused']); self.assertEqual(len(r['trace']), 1)
        self.assertEqual(b.states['LVDC']['step_sequence'], 1)

    def test_conflicts_and_duration_fail_before_connection(self):
        events = [('LM','radar',9), ('LM','pipa_batch',0o37), ('LM','pulse',0o37),
                  ('LM','input',0o33), ('AGS','input',4), ('AGS','input',12),
                  ('AGS','ags_packet',0o14), ('AGS','ags_packet',0o17), ('AGS','input',15)]
        for name, action, address in events:
            p = fixture(); p['events'][0].update(computer=name, action=action, address=address, value=0)
            with self.subTest(event=p['events'][0]), patch('cfs_vehicle.Bridge') as factory:
                with self.assertRaises(ValueError): run(.04, navigation=True, procedure=p)
                factory.assert_not_called()
        with patch('cfs_vehicle.Bridge') as factory:
            with self.assertRaises(ValueError): run(.06, procedure=fixture())
            factory.assert_not_called()

    def test_receiver_conflicts_and_schedule_copy(self):
        p = fixture(); p['duration'] = 6
        p['events'][0].update(computer='AGS', action='deda_buffer', address=0o414, value=10000)
        with self.assertRaises(ValueError): VehicleProcedure(p,6,True,True)
        p = fixture(); s = VehicleProcedure(p,.04,False,False)
        p['events'][0]['value'] = 99
        self.assertEqual(s.events[0][0]['value'], 7)

    def test_cleanup_failure_still_pauses_remaining_computers(self):
        b = bridge(); b.fail_pause = 'LM'
        with patch('cfs_vehicle.Bridge', return_value=b): r = run(.04, procedure=fixture())
        self.assertFalse(r['all_computers_paused']); self.assertFalse(r['procedure']['passed'])
        self.assertEqual([c[0] for c in b.calls if c[1]=='pause'], ['LM','CM','AGS','LVDC'])


if __name__ == '__main__': unittest.main()
