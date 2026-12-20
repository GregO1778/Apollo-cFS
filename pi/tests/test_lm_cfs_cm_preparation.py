import unittest
from unittest.mock import patch
from test_cm_cfs_lm_preparation import Bridge
from lm_cfs_cm_preparation import PreparedLm

class CmPreparationTests(unittest.TestCase):
    def prepared(self,b):
        def prepare(cm):
            cm.advance(.06);cm.wire_capture_enabled=True
            return dict(sequence=0,cycle=-1)
        with patch('lm_cfs_cm_preparation.prepare_cm',prepare):return PreparedLm(b)
    def test_prepared_cm_waits_for_other_original_clocks(self):
        b=Bridge();lm=self.prepared(b);b.calls.clear();lm.advance(.10)
        self.assertEqual([r[2] for r in b.calls if r[:2]==('CM','step')],[4,5])
        self.assertEqual([r[2] for r in b.calls if r[:2]==('LM','step')],[1,2,3,4,5])
        self.assertTrue(all(s['step_sequence']==5 for s in b.states.values()))
        self.assertEqual(lm.prepared_cm.sequence,lm.sequence)
    def test_prepared_computer_failure_stops_catchup(self):
        b=Bridge();lm=self.prepared(b);b.states['CM']['fault']=1
        with self.assertRaises(ValueError):lm.advance(.02)
    def test_attached_queues_are_not_consumed_twice(self):
        b=Bridge();lm=self.prepared(b);lm.cm_attached=True;b.calls.clear();lm.advance(.10)
        self.assertFalse(any(r[1]=='wire_pop' for r in b.calls))
