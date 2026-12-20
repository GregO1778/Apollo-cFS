"""Live cFS LM lamp test with paused CM isolation; run from the full app folder."""
import json
from pathlib import Path
import socket
import time
from original_cfs_client import encode,TARGETS
from original_runtime import decode_dsky

def main():
    report={'passed':False,'full_mission_validated':False};latest={}
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as t,socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as c:
        t.bind(('127.0.0.1',5013));t.settimeout(.25);c.connect(('127.0.0.1',8052));c.settimeout(3)
        def send(name,action,address=0,value=0):
            c.send(encode(name,action,address,value))
            if json.loads(c.recv(1024)).get('queued_on_bus') is not True:raise ValueError('Command not queued')
        def wait(predicate):
            deadline=time.monotonic()+10
            while time.monotonic()<deadline:
                try:s=json.loads(t.recv(8192))
                except socket.timeout:continue
                if s.get('fault'):raise ValueError('cFS app fault')
                latest[s['computer']]=s
                if predicate():return
            raise TimeoutError('Expected cFS telemetry not observed')
        try:
            for name in TARGETS:send(name,'pause')
            wait(lambda:len(latest)==4 and all(x['paused'] for x in latest.values()))
            baseline=latest['CM'];send('LM','resume')
            wait(lambda:latest['LM']['paused']==0)
            for key in [18,17,3,5,28]:
                start=latest['LM']['cycles'];send('LM','input',0o15,key)
                wait(lambda:latest['LM']['cycles']>=start+20000)
                start=latest['LM']['cycles'];send('LM','input',0o15,0)
                wait(lambda:latest['LM']['cycles']>=start+10000)
            def lamp_complete():
                d=decode_dsky(latest['LM']['state']['relays'])
                return d['verb']=='88' and d['noun']=='88' and d['registers']==['+88888']*3
            wait(lamp_complete)
            send('LM','pause');wait(lambda:latest['LM']['paused']==1)
            after=latest['CM']
            assert after['cycles']==baseline['cycles'] and after['state']==baseline['state'], 'Paused CM changed during LM operation'
            display=decode_dsky(latest['LM']['state']['relays'])
            assert display['verb']=='88' and display['noun']=='88' and display['registers']==['+88888']*3
            report.update(passed=True,lm_display=display,cm_before=baseline,cm_after=after,lm_after=latest['LM'])
        except Exception as exc:report.update(error=str(exc),last_observed=latest)
        finally:
            for name in TARGETS:
                try:c.send(encode(name,'pause'))
                except OSError:pass
    (Path(__file__).parent/'validation/cfs-dsky-isolation.json').write_text(json.dumps(report,indent=2)+'\n')
    print('PASS' if report['passed'] else 'FAIL: '+report['error']);return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
