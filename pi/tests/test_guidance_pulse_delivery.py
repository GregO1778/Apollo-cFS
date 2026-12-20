import unittest
from types import SimpleNamespace as NS
from guidance_pulse_delivery import deliver
class GroupedPulses(unittest.TestCase):
 def computer(self,grouped):
  calls=[];bridge=NS(states={'CM':{'paused':True,'fault':0}},command=lambda *args:calls.append(args))
  c=NS(target='CM',bridge=bridge,bulk_sensor_feedback=grouped,lib=NS(cpu_pulse=lambda *args:(calls.append(args) or 0)))
  return c,calls
 def test_grouped_and_individual_have_identical_ordered_pulse_meaning(self):
  for address,kind,count in ((0o32,(0o21,0o23),257),(0o34,(0o21,0o23),-129),(0o37,(0,2),2001),(0o41,(0,2),-1001)):
   a,left=self.computer(False);b,right=self.computer(True);deliver(a,address,count,*kind);deliver(b,address,count,*kind)
   expanded=[]
   for target,action,counter,n in right:expanded.extend([(counter,kind[0] if n>0 else kind[1])]*abs(n))
   self.assertEqual(left,expanded);self.assertLess(len(right),len(left))
 def test_zero_is_not_a_counter_reset(self):
  c,calls=self.computer(True);deliver(c,0o32,0,0o21,0o23);self.assertEqual(calls,[])
 def test_failure_stops_without_retry_or_remaining_groups(self):
  c,calls=self.computer(True)
  def send(*args):
   calls.append(args)
   if len(calls)==2:raise ValueError('uncertain acknowledgment')
  c.bridge.command=send
  with self.assertRaises(ValueError):deliver(c,0o32,400,0o21,0o23)
  self.assertEqual(len(calls),2)
 def test_active_or_faulted_computer_rejected_before_delivery(self):
  for field,value in (('paused',False),('fault',1)):
   c,calls=self.computer(True);c.bridge.states['CM'][field]=value
   with self.assertRaises(ValueError):deliver(c,0o32,10,0o21,0o23)
   self.assertEqual(calls,[])
 def test_unknown_grouped_counter_kind_rejected(self):
  c,calls=self.computer(True)
  with self.assertRaises(ValueError):deliver(c,0o32,10,1,3)
  self.assertEqual(calls,[])
if __name__=='__main__':unittest.main()
