"""Original P27/P51/V47 to FP8 synthetic navigation-transfer bench.

No flags or erasable navigation cells are written by the host. Not a historical
mission initial state, calibrated telescope or complete physical alignment.
"""
import argparse
import ctypes
import hashlib
from fractions import Fraction
import json
from pathlib import Path
from lm_star_alignment import procedure as alignment_procedure
from navigation_initialization import compile_bytes
from navigation_link import NavigationLink
from p27_inputs import KEYS
from procedure_schedule import validate, tick, resolve

ROOT=Path(__file__).resolve().parent


def procedure(initialization_bytes=None, *, body_to_inertial=None):
    source=(ROOT/'scenarios/dual-agc-initialization.json').read_bytes() if initialization_bytes is None else initialization_bytes
    p=compile_bytes(source)['procedure']
    p['events']=[e for e in p['events'] if e['computer']=='LM']
    p['checks']=[c for c in p['checks'] if c['computer']=='LM']
    start=tick(p['duration'])+5
    aligned=alignment_procedure(body_to_inertial)
    for field in ('events','checks'):
        p[field]+=[{**x,'at':(tick(x['at'])+start)/50} for x in aligned[field]]
    now=start+tick(aligned['duration'])+50
    def event(computer,action,address,value):
        p['events'].append(dict(at=now/50,computer=computer,action=action,address=address,value=value))
    event('AGS','input',5,0o757777);now+=55
    event('AGS','input',5,0o777777);now+=55
    event('AGS','deda_buffer',0o414,10000);now+=150
    for key in ('VERB','4','7','ENTER'):
        event('LM','input',0o15,KEYS[key]);now+=10
        event('LM','input',0o15,0);now+=5
    now+=150
    event('LM','input',0o32,0o57777);now+=10
    event('LM','input',0o32,0o77777);now+=3000
    p['name']='Original P27/P51/V47 to FP8, synthetic states and optical observations'
    p['duration']=now/50
    p['checks']+=[dict(at=now/50,computer='AGS',path=['state','navigation_initialization','word_count'],equals=16),
                 dict(at=now/50,computer='AGS',path=['state','navigation_initialization','initialize_flag'],equals=0),
                 dict(at=now/50,computer='LM',path=['state','pgns_initialization','reference_matrix_valid'],equals=1)]
    p['events'].sort(key=lambda e:e['at']);p['checks'].sort(key=lambda c:c['at'])
    validate(p);return p


def run_native(p, quantum_seconds=.02, computer_factory=None):
    from original_runtime import Computer
    validate(p)
    if type(quantum_seconds) not in (int,float) or quantum_seconds not in (.001,.005,.01,.02):
        raise ValueError('Navigation quantum must be 1, 5, 10 or 20 milliseconds')
    quantum=Fraction(str(quantum_seconds))
    subdivisions=int(Fraction(1,50)/quantum)
    frequency=int(1/quantum)
    factory=computer_factory or Computer
    computers={'LM':factory('Luminary210'),'AGS':factory('FP8')}
    lm,ags=computers['LM'],computers['AGS'];lm.lib.cpu_navigation_enable(1)
    link=NavigationLink();events={};checks={};report=dict(procedure_sha256=hashlib.sha256(json.dumps(p,sort_keys=True).encode()).hexdigest(),passed=False,checks=[],full_navigation_initialization_validated=False,full_mission_validated=False)
    for e in p['events']:events.setdefault(tick(e['at'])*subdivisions,[]).append(e)
    for c in p['checks']:checks.setdefault(tick(c['at'])*subdivisions,[]).append(c)
    transmitted=[];zero_count=0;receiver_history=[];last_receiver=None
    deliveries=0;maximum_lateness=Fraction(0)
    try:
        for sequence in range(tick(p['duration'])*subdivisions+1):
            if sequence:
                for computer in computers.values():computer.advance(quantum_seconds,ceil_boundary=True)
            state=lm.status()
            ags_state=ags.status();receiver=ags_state['navigation_initialization']
            from navigation_receipt import append_receipt
            append_receipt(receiver_history,ags_state,[lm.lib.cpu_memory(4,0o171+i) for i in range(14)])
            signature=(receiver['word_count'],receiver['data_received_flag'],receiver['initialize_flag'])
            if signature!=last_receiver:
                receiver_history.append(dict(at=sequence/frequency,receiver=receiver,source=[lm.lib.cpu_memory(4,0o171+i) for i in range(14)]))
                last_receiver=signature
            if state['cdu_zero_assertions']>zero_count:
                for axis in range(3):ags.lib.cpu_port_packet(axis,0)
                zero_count=state['cdu_zero_assertions']
            word=ctypes.c_uint();cycle=ctypes.c_ulonglong()
            while True:
                result=lm.lib.cpu_navigation_pop(ctypes.byref(word),ctypes.byref(cycle))
                if result<0:raise ValueError('Navigation capture overflow')
                if not result:break
                link.transmit(word.value,cycle.value)
                transmitted.append(dict(word=word.value,cycle=cycle.value))
            now=Fraction(sequence,frequency)
            due=[d for d,w in link.pending if d<=now]
            link.deliver(now,lambda word:ags.lib.cpu_port_packet(0o17,word))
            deliveries+=len(due)
            maximum_lateness=max([maximum_lateness]+[now-d for d in due])
            for c in checks.get(sequence,[]):
                actual=resolve({'state':computers[c['computer']].status()},c['path'])
                passed=type(actual) is type(c['equals']) and actual==c['equals']
                report['checks'].append({**c,'actual':actual,'passed':passed})
                if not passed:raise ValueError('Failed navigation check: '+str(c))
            for e in events.get(sequence,[]):
                comp=computers[e['computer']]
                if e['action']=='input':result=comp.lib.cpu_input(e['address'],e['value'])
                elif e['action']=='deda_buffer':result=comp.lib.cpu_deda(f"{e['address']:03o}{int(e['value']<0)}{abs(e['value']):05d}".encode())
                else:raise ValueError('Unsupported bench input')
                if result:raise ValueError('Hardware input rejected')
        report['passed']=True
    except Exception as exc:report['error']=str(exc)
    report.update(final_computers={n:{'state':c.status()} for n,c in computers.items()},
                  navigation=link.snapshot(),transmitted=transmitted,receiver_history=receiver_history,common_zero_assertions=zero_count,
                  ags_epoch_cells={format(a,'04o'):ags.lib.cpu_memory(0,a) for a in [*range(0o200,0o203),*range(0o204,0o207),*range(0o420,0o423),*range(0o424,0o427),0o520,0o521,0o524,0o525]},
                  ags_navigation_cells={format(a,'04o'):ags.lib.cpu_memory(0,a) for a in [*range(0o340,0o343),*range(0o360,0o363),0o353,0o377,0o400,0o414]},
                  ags_format_visits=ags.lib.cpu_visits(0o1405),
                  quantum_seconds=quantum_seconds,delivery_timing=dict(deliveries=deliveries,maximum_lateness_seconds=float(maximum_lateness),within_quantum=maximum_lateness<quantum),ags_source_buffer=[lm.lib.cpu_memory(4,0o171+i) for i in range(14)])
    report['transfer_assessment']=assess_transfer(report)
    report['passed']=report['passed'] and report['transfer_assessment']['passed'] and maximum_lateness<quantum
    return report


def assess_transfer(report, expected=None):
    records=[r for r in report.get('receiver_history',[]) if r['receiver']['word_count']==16 and r['receiver']['data_received_flag']&0o400000]
    if not records:return dict(passed=False,error='No complete receiver buffer observed')
    received=records[0]['receiver']['buffer']
    source=records[0].get('source')
    if expected is None:
        if source is None:return dict(passed=False,error='No independently supplied expected words')
        order=(0,2,4,12,1,3,5,13,6,8,10,12,7,9,11,13)
        expected=[(source[i]<<3)&0o777777 for i in order]
    consumed=any(r['at']>records[0]['at'] and r['receiver']['data_received_flag']==0 for r in report['receiver_history'])
    return dict(passed=report['passed'] and received==expected and consumed,
                received=received,expected=expected,complete_at=records[0]['at'],data_consumed=consumed,
                scope='Original V47 generation, sixteen-word transport and FP8 consumption; synthetic mission inputs',
                full_navigation_initialization_validated=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--native',action='store_true');parser.add_argument('--quantum',type=float,default=.02,choices=(.001,.005,.01,.02));parser.add_argument('--output',type=Path);args=parser.parse_args()
    p=procedure()
    if not args.native:
        (ROOT/'scenarios/cfs-v47-navigation.json').write_text(json.dumps(p,indent=2)+'\n')
    if args.native:
        r=run_native(p,args.quantum);(args.output or ROOT/'validation/native-v47-navigation.json').write_text(json.dumps(r,indent=2)+'\n')
        print('PASS' if r['passed'] else 'FAIL: '+r.get('error','Unknown'));return 0 if r['passed'] else 1
    return 0
if __name__=='__main__':raise SystemExit(main())
