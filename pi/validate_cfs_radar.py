"""Verify radar command delivery/status on paused cFS apps, not acquisition."""
import json
from pathlib import Path
import socket
import time
from original_cfs_client import encode, encode_radar, TARGETS

def main():
    report={'passed':False,'full_mission_validated':False,'scope':'radar command transport, timed engine request and CM isolation; externally triggered request'}
    latest={}
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as t, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as c:
        t.bind(('127.0.0.1',5013));t.settimeout(.25)
        c.connect(('127.0.0.1',8052));c.settimeout(3)
        def send(packet):
            c.send(packet)
            if json.loads(c.recv(1024)).get('queued_on_bus') is not True:raise RuntimeError('Not queued')
        def wait(predicate):
            deadline=time.monotonic()+10
            while time.monotonic()<deadline:
                try:s=json.loads(t.recv(8192))
                except socket.timeout:continue
                if s.get('fault'):raise RuntimeError('App fault')
                latest[s['computer']]=s
                if predicate():return
            raise TimeoutError('Expected telemetry missing')
        try:
            for name in TARGETS:send(encode(name,'pause'))
            wait(lambda:len(latest)==4 and all(s['paused'] for s in latest.values()))
            cm=latest['CM']['state'];lm_cycles=latest['LM']['cycles']
            for selection in (1,2,4,5,6,7):send(encode_radar(selection,16000+selection))
            wait(lambda:latest['LM']['state']['radar']['ready_mask']==0o366 and
                 latest['LM']['state']['radar']['samples'][7]==16007)
            accepted=latest['LM']['state']['radar']
            send(encode_radar(7,0,False))
            wait(lambda:latest['LM']['state']['channel33']&0o20 and not(latest['LM']['state']['radar']['ready_mask']&128))
            assert latest['LM']['cycles']==lm_cycles
            assert latest['CM']['state']==cm
            send(encode_radar(7,12345))
            before_requests=latest['LM']['state']['radar']['requests']
            send(encode('LM','input',0o13,0o17))
            send(encode('LM','resume'))
            wait(lambda:latest['LM']['state']['radar']['requests']>before_requests)
            assert latest['LM']['state']['radar']['word']==12345
            send(encode('LM','pause'));wait(lambda:latest['LM']['paused']==1)
            assert latest['CM']['state']==cm
            report.update(passed=True,accepted=accepted,after=latest['LM'],cm_unchanged=True)
        except Exception as exc:report.update(error=str(exc),last_observed=latest)
        finally:
            for name in TARGETS:
                try:send(encode(name,'pause'))
                except OSError:pass
    (Path(__file__).parent/'validation/cfs-radar-transport.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report));return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
