import unittest
from types import SimpleNamespace as NS
from cfs_wire_capture import drain
class WireCaptureTests(unittest.TestCase):
 def bridge(self,groups):
  calls=[]
  def command(*args):
   calls.append(args);rows,empty=groups.pop(0)
   return {'cycles':100,'state':{'wire_batch':rows,'wire_batch_empty':empty}}
  return NS(command=command),calls
 def test_full_group_and_partial_tail_preserve_every_field(self):
  rows=[[5,i,i,i+1] for i in range(10)];b,calls=self.bridge([(rows[:8],False),(rows[8:],True)])
  actual=drain(b,'CM');self.assertEqual(actual,[dict(zip(('address','value','cycle','sequence'),r)) for r in rows]);self.assertEqual(len(calls),2)
 def test_empty_queue_is_confirmed_once(self):
  b,calls=self.bridge([([],True)]);self.assertEqual(drain(b,'LM'),[]);self.assertEqual(len(calls),1)
 def test_incomplete_future_invalid_and_duplicate_groups_fail(self):
  for rows,empty in [([],False),([[5,1,101,1]],True),([[5,True,1,1]],True),([[5,1,1,1],[5,1,2,1]],True),([[5,1,1,1]],None),([[5,1,1,1]]*9,True)]:
   b,calls=self.bridge([(rows,empty)])
   with self.subTest(rows=rows,empty=empty),self.assertRaises(ValueError):drain(b,'CM')
   self.assertEqual(len(calls),1)
 def test_missing_ack_is_not_retried(self):
  calls=[]
  def send(*args):calls.append(args);raise TimeoutError('lost ack')
  with self.assertRaises(TimeoutError):drain(NS(command=send),'CM')
  self.assertEqual(len(calls),1)
if __name__=='__main__':unittest.main()
