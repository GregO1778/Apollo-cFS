"""Exercise a running original-engine cFS bench over loopback; GPL-2.0-or-later.

This pauses and resumes all four apps. It is not a spacecraft mission test.
"""
import argparse
from fractions import Fraction
import json
from pathlib import Path
import socket
import time
from original_cfs_client import TARGETS, encode

RATES={'LM':Fraction(1024000,12),'CM':Fraction(1024000,12),
       'AGS':Fraction(1024000),'LVDC':Fraction(2048000,168)}

def validate_sample(sample):
    if not isinstance(sample,dict) or sample.get('computer') not in TARGETS:
        raise ValueError('Unknown telemetry computer')
    for key in ('cycles','scheduler_ticks','paused','fault'):
        if type(sample.get(key)) is not int or sample[key]<0:
            raise ValueError('Invalid telemetry field: '+key)
    if sample['paused'] not in (0,1) or sample['fault']:
        raise ValueError('App fault or invalid pause state')
    state=sample.get('state')
    if not isinstance(state,dict) or state.get('cycles')!=sample['cycles'] or state.get('failure',0):
        raise ValueError('Engine state missing, inconsistent or faulted')
    return sample

def check_interval(first,last,running):
    validate_sample(first);validate_sample(last)
    name=first['computer']
    if last['computer']!=name:raise ValueError('Mixed computers')
    ticks=last['scheduler_ticks']-first['scheduler_ticks']
    cycles=last['cycles']-first['cycles']
    if ticks<=0:raise ValueError('Scheduler did not advance')
    if first['paused']!=int(not running) or last['paused']!=int(not running):
        raise ValueError('Requested pause state not observed')
    expected=RATES[name]*ticks/100 if running else Fraction(0)
    # Endpoint instruction completion can overshoot the requested cycle target.
    tolerance=RATES[name]/1000 if running else 0
    if cycles<0 or abs(cycles-expected)>tolerance:
        raise ValueError(name+': cycle rate or pause invariant failed')
    return {'scheduler_ticks':ticks,'cycles':cycles,'expected_cycles':float(expected),
            'tolerance_cycles':float(tolerance)}

def collect(sock,running,seconds,timeout):
    first={};last={};deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        try:raw=sock.recv(8192)
        except socket.timeout:continue
        sample=validate_sample(json.loads(raw));name=sample['computer']
        if sample['paused']!=int(not running):continue
        if name in last and (sample['scheduler_ticks']<last[name]['scheduler_ticks'] or sample['cycles']<last[name]['cycles']):
            raise ValueError(name+': telemetry regressed')
        first.setdefault(name,sample);last[name]=sample
        if len(first)==4 and all(last[n]['scheduler_ticks']-first[n]['scheduler_ticks']>=seconds*100 for n in TARGETS):
            return {n:{'first':first[n],'last':last[n],**check_interval(first[n],last[n],running)} for n in TARGETS}
    raise TimeoutError('Missing telemetry or insufficient scheduler progress; observed '+', '.join(sorted(last)))

def command_all(sock,action):
    for name in TARGETS:
        sock.send(encode(name,action))
        if json.loads(sock.recv(1024)).get('queued_on_bus') is not True:
            raise ValueError(name+': command was not queued')

def drain(sock):
    sock.setblocking(False)
    try:
        while True:sock.recv(8192)
    except BlockingIOError:pass
    finally:sock.settimeout(.25)

def run(seconds=2,timeout=15):
    report={'test':'original-cfs-runtime-acceptance','passed':False,
            'spacecraft_mission_validated':False,'phases':{}}
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as telemetry, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as command:
        telemetry.bind(('127.0.0.1',5013));telemetry.settimeout(.25)
        command.connect(('127.0.0.1',8052));command.settimeout(3)
        try:
            for phase,running in [('initial_pause',False),('running',True),('final_pause',False)]:
                drain(telemetry)
                command_all(command,'resume' if running else 'pause')
                report['phases'][phase]=collect(telemetry,running,seconds,timeout)
            report['passed']=True
        except Exception as exc:report['error']=str(exc)
        finally:
            # Best effort only: never claim cleanup succeeded from an ACK alone.
            for name in TARGETS:
                try:command.send(encode(name,'pause'))
                except OSError:pass
            report['cleanup']='Pause requested for all apps; final_pause evidence confirms only completed runs.'
    return report

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=int,default=2,choices=range(1,61),metavar='1..60')
    p.add_argument('--timeout',type=int,default=15)
    p.add_argument('--output',type=Path,default=Path('original-cfs-runtime-results.json'))
    args=p.parse_args()
    if args.timeout<=args.seconds:p.error('timeout must exceed seconds')
    try:report=run(args.seconds,args.timeout)
    except Exception as exc:report={'passed':False,'error':str(exc),'spacecraft_mission_validated':False}
    args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    print('PASS' if report['passed'] else 'FAIL: '+report['error'])
    return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
