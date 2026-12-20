import copy,json,math,unittest
from types import SimpleNamespace
from cfs_barrier_batch import step_all
from original_cfs_client import TARGETS
from validate_original_cfs import RATES
class FakeBridge:
    def __init__(self,fault=None):
        self.states={n:dict(computer=n,cycles=0,scheduler_ticks=0,paused=1,fault=0,step_sequence=0,state={'cycles':0},command_count=0,rejected_commands=0) for n in TARGETS}
        self.request=None;self.failures=[];self.sent=0;self.confirmed=0;self.packets=[];self.fault=fault
        def receive(n):
            if fault=='ack-missing':raise TimeoutError('missing bus ack')
            return json.dumps({'queued_on_bus':fault!='ack-rejected'}).encode()
        self.commands=SimpleNamespace(send=self.packets.append,recv=receive)
    def wait(self,predicate):
        if self.fault=='missing-telemetry':raise TimeoutError('missing applied telemetry')
        for n in reversed(TARGETS):
            s=self.states[n];s.update(command_count=1,last_operation=6,last_address=1,last_value=2,step_sequence=1,cycles=math.ceil(RATES[n]/50),state={'cycles':math.ceil(RATES[n]/50)})
        if self.fault=='extra-command':self.states['CM']['command_count']=2
        if self.fault=='payload':self.states['AGS']['last_value']=3
        if self.fault=='barrier':self.states['LVDC']['step_sequence']=0
        if not predicate():raise TimeoutError('predicate not satisfied')
    def _failure(self,error):self.failures.append(str(error))
class BatchTests(unittest.TestCase):
    def test_all_acks_and_clocks_are_confirmed(self):
        b=FakeBridge();step_all(b,1);self.assertEqual((b.sent,b.confirmed),(4,4));self.assertEqual(len(b.packets),4);self.assertFalse(b.failures);self.assertIsNone(b.request)
    def test_each_failure_prevents_success_and_no_retry(self):
        for fault in ('ack-missing','ack-rejected','missing-telemetry','extra-command','payload','barrier'):
            b=FakeBridge(fault)
            with self.assertRaises((ValueError,TimeoutError)):step_all(b,1)
            self.assertEqual(b.sent,4);self.assertEqual(b.confirmed,0);self.assertEqual(len(b.failures),1)
            with self.assertRaises(ValueError):step_all(b,2)
            self.assertEqual(b.sent,4)
    def test_invalid_barrier_rejected_before_mutation(self):
        for sequence in (0,True,2,2147483648):
            b=FakeBridge()
            with self.assertRaises(ValueError):step_all(b,sequence)
            self.assertEqual(b.sent,0)
if __name__=='__main__':unittest.main()
