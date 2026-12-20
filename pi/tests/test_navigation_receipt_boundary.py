import unittest
from types import SimpleNamespace
from navigation_receipt import append_receipt
from ags_retained_recovery import RecoverySession
class ReceiptBoundaryTests(unittest.TestCase):
 def test_old_receipt_is_not_replayed_in_new_window(self):
  state={'navigation_receipt':dict(count=1,received_cycle=100,consumed_cycle=120,buffer=list(range(16)))};history=[]
  append_receipt(history,state,[],after_cycle=200);self.assertEqual(history,[])
  state['navigation_receipt'].update(count=2,received_cycle=300,consumed_cycle=320)
  append_receipt(history,state,[],after_cycle=200);self.assertEqual([r['receipt_event'] for r in history],['received','consumed'])
  append_receipt(history,state,[],after_cycle=200);self.assertEqual(len(history),2)
 def test_window_preserves_unconsumed_transfer_and_history(self):
  state=dict(cycles=200,navigation_initialization=dict(data_received_flag=0o400000));s=RecoverySession(SimpleNamespace(states={'AGS':{'state':state}}));s.history=['prior']
  with self.assertRaises(ValueError):s.begin_navigation_observation()
  self.assertEqual(s.history,['prior']);self.assertEqual(s.receipt_after_cycle,0)
  state['navigation_initialization']['data_received_flag']=0;s.begin_navigation_observation();self.assertEqual(s.history,[]);self.assertEqual(s.receipt_after_cycle,200)
