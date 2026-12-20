import copy,json,struct,unittest
from types import SimpleNamespace
from cfs_asa_batch import deliver
class Bridge:
 def __init__(self,fault=None):
  self.states={'AGS':dict(command_count=5,rejected_commands=0,paused=1,fault=0,cycles=40960,step_sequence=2)}
  self.request=None;self.failures=[];self.sent=0;self.confirmed=0;self.packets=[];self.fault=fault;self.consumed=0;self.windows=[]
  def ack(size):
   if fault=='missing-ack':raise TimeoutError('Missing queue receipt')
   return json.dumps({'queued_on_bus':fault!='rejected-ack'}).encode()
  self.commands=SimpleNamespace(send=self.packets.append,recv=ack)
 def _failure(self,error):self.failures.append(str(error))
 def wait(self,predicate):
  if self.fault=='missing-telemetry':raise TimeoutError('Missing applied receipt')
  self.assert_initial=predicate()
  pending=self.packets[self.consumed:];self.windows.append(len(pending))
  for packet in pending:
   _,_,operation,_,address,value=struct.unpack('!4sBBHii',packet);s=copy.deepcopy(self.states['AGS']);s.update(command_count=s['command_count']+1,last_operation=operation,last_address=address,last_value=value)
   if self.fault=='missing-count':s['command_count']+=1
   if self.fault=='payload':s['last_value']+=1
   if self.fault=='rejection':s['rejected_commands']+=1
   if self.fault=='execution':s['cycles']+=1
   if self.fault=='barrier':s['step_sequence']+=1
   self.states['AGS']=s;self.consumed+=1
   if predicate():return
   if predicate():raise AssertionError('Duplicate receipt completed batch')
  raise TimeoutError('Incomplete confirmation')
class AsaBatchTests(unittest.TestCase):
 def test_all_zero_and_nonzero_packets_are_individually_confirmed(self):
  b=Bridge();deliver(b,[0,-1,131071],[0,4095,3]);self.assertEqual((b.sent,b.confirmed),(6,6));self.assertEqual(b.states['AGS']['cycles'],40960);self.assertFalse(b.assert_initial);self.assertEqual(b.windows,[2,2,2])
  self.assertEqual([struct.unpack('!4sBBHii',p)[-2:] for p in b.packets],[(0o14,0),(0o15,0o777777),(0o16,131071),(0o13,0),(0o11,4095),(0o12,3)])
  self.assertIsNone(b.request);self.assertFalse(b.failures)
 def test_acceleration_only_preserves_three_confirmations(self):
  b=Bridge();deliver(b,[-131072,0,1],[]);self.assertEqual((b.sent,b.confirmed),(3,3))
 def test_transport_and_execution_faults_latch_without_retry(self):
  for fault in ('missing-ack','rejected-ack','missing-telemetry','missing-count','payload','rejection','execution','barrier'):
   with self.subTest(fault=fault):
    b=Bridge(fault)
    with self.assertRaises((ValueError,TimeoutError)):deliver(b,[0,0,0],[0,0,0])
    self.assertEqual(b.sent,2);self.assertEqual(len(b.failures),1);self.assertIsNone(b.request)
    with self.assertRaises(ValueError):deliver(b,[0,0,0],[0,0,0])
    self.assertEqual(b.sent,2)
 def test_invalid_sensor_values_do_not_send_anything(self):
  for a,g in [([0,0,131072],[]),([False,0,0],[]),([0,0,0],[0,4096,0]),([0,0,0],[0]),([0,float('nan'),0],[])]:
   b=Bridge()
   with self.assertRaises(ValueError):deliver(b,a,g)
   self.assertEqual(b.sent,0)
 def test_unpaused_or_faulted_runtime_rejected_before_send(self):
  for key,value in [('paused',0),('fault',1)]:
   b=Bridge();b.states['AGS'][key]=value
   with self.assertRaises(ValueError):deliver(b,[0,0,0],[])
   self.assertEqual(b.sent,0)
if __name__=='__main__':unittest.main()
