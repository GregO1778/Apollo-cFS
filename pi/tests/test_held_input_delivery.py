import unittest
from held_input_delivery import HeldInputs
class HeldInputTests(unittest.TestCase):
 def test_held_values_and_independent_spaces(self):
  d=HeldInputs(True);calls=[]
  def port(a,v):calls.append(('port',a,v))
  def bank(a,v):calls.append(('bank',a,v))
  values=[dict(port=1,value=0),dict(bank=1,value=0)]
  d.deliver(values,port,bank);d.deliver(values,port,bank)
  d.deliver([dict(bank=1,value=2)],port,bank)
  self.assertEqual(calls,[('port',1,0),('bank',1,0),('bank',1,2)])
  self.assertEqual((d.writes,d.skipped),(3,2))
 def test_failure_does_not_record_delivery(self):
  d=HeldInputs(True)
  def fail(a,v):raise ValueError('unacknowledged')
  with self.assertRaises(ValueError):d.deliver([dict(port=1,value=4)],fail,None)
  self.assertEqual(d.previous,{})
  calls=[];d.deliver([dict(port=1,value=4)],lambda a,v:calls.append(v),None)
  self.assertEqual(calls,[4])
 def test_disabled_preserves_every_write(self):
  d=HeldInputs(False);calls=[]
  for _ in range(2):d.deliver([dict(port=1,value=0)],lambda a,v:calls.append(v),None)
  self.assertEqual(calls,[0,0])
if __name__=='__main__':unittest.main()
