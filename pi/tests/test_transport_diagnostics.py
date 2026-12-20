import copy,json,socket,unittest
from unittest.mock import patch
from cfs_vehicle import Bridge
from original_cfs_client import ACTIONS

def sample(count=0):
    return dict(computer='LM',cycles=0,scheduler_ticks=1,paused=1,fault=0,state=dict(cycles=0),
                command_count=count,rejected_commands=0,step_sequence=0,last_operation=ACTIONS['pause'],last_address=0,last_value=0)

class Socket:
    def __init__(self,items=()):self.items=list(items);self.sent=[]
    def bind(self,*a):pass
    def connect(self,*a):pass
    def settimeout(self,*a):pass
    def close(self):pass
    def send(self,raw):self.sent.append(raw);return len(raw)
    def recv(self,size):
        item=self.items.pop(0) if self.items else socket.timeout('injected timeout')
        if isinstance(item,Exception):raise item
        return item

class TransportDiagnosticsTests(unittest.TestCase):
    def bridge(self,acks=(),telemetry=()):
        t=Socket(telemetry);c=Socket(acks)
        with patch('cfs_vehicle.socket.socket',side_effect=[t,c]):b=Bridge()
        b.states={'LM':sample()};self.addCleanup(b.close);return b,c
    def test_ack_timeout_identifies_request_and_never_retries(self):
        b,c=self.bridge()
        with self.assertRaisesRegex(TimeoutError,'LM pause.*acknowledgement'):b.command('LM','pause')
        d=b.diagnostics();self.assertEqual(len(c.sent),1);self.assertEqual(d['commands_confirmed'],0)
        self.assertEqual(d['recent_failures'][0]['request']['prior_command_count'],0)
        self.assertEqual(d['recent_failures'][0]['phase'],'acknowledgement')
    def test_applied_telemetry_timeout_distinguished_from_ack(self):
        b,c=self.bridge([b'{"queued_on_bus":true}']);b.started=0
        with patch('cfs_vehicle.time.monotonic',side_effect=[0,0,6,7]):
            with self.assertRaisesRegex(TimeoutError,'telemetry'):b.command('LM','pause')
        self.assertEqual(b.diagnostics()['recent_failures'][0]['phase'],'telemetry')
        self.assertEqual(len(c.sent),1)
    def test_confirmation_mismatch_is_not_silently_accepted(self):
        s=sample(1);s['last_value']=9
        b,c=self.bridge([b'{"queued_on_bus":true}'],[json.dumps(s).encode()])
        with self.assertRaisesRegex(ValueError,'confirmation.*differs'):b.command('LM','pause')
        self.assertEqual(b.diagnostics()['recent_failures'][0]['observed']['LM']['last_value'],9)
    def test_successful_cleanup_preserves_failure_context(self):
        b,c=self.bridge([socket.timeout(),b'{"queued_on_bus":true}'],[json.dumps(sample(1)).encode()])
        with self.assertRaises(TimeoutError):b.command('LM','pause')
        before=copy.deepcopy(b.diagnostics()['recent_failures'])
        b.command('LM','pause');d=b.diagnostics()
        self.assertEqual(d['recent_failures'],before);self.assertEqual(d['commands_sent'],2)
        self.assertEqual(d['commands_confirmed'],1);self.assertEqual(d['telemetry_received'],1)
    def test_bounded_failure_log_and_snapshot_isolation(self):
        b,c=self.bridge()
        for _ in range(12):
            with self.assertRaises(TimeoutError):b.command('LM','pause')
        d=b.diagnostics();self.assertEqual(len(d['recent_failures']),8)
        d['recent_failures'][0]['observed']['LM']['cycles']=999
        self.assertEqual(b.diagnostics()['recent_failures'][0]['observed']['LM']['cycles'],0)
    def test_bad_telemetry_preserves_last_valid_state(self):
        b,c=self.bridge(telemetry=[b'not-json']);before=copy.deepcopy(b.states)
        with self.assertRaises(ValueError):b.wait(lambda:False)
        self.assertEqual(b.states,before);self.assertEqual(b.diagnostics()['recent_failures'][0]['phase'],'telemetry')

if __name__=='__main__':unittest.main()
