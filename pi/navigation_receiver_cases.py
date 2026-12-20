"""Synthetic FP8 serial-interface edge cases, using original DEDA processing."""
import copy,json
from pathlib import Path
from validate_navigation_receiver import run as native_run

def cases():
    base=json.loads((Path(__file__).parent/'scenarios/cfs-ags-initialization-receiver.json').read_text())
    def check(at,name,value):
        return dict(at=at,computer='AGS',path=['state','navigation_initialization',name],equals=value)
    result={}
    p=copy.deepcopy(base);p['events'][3]['value']=0o77774<<2
    p['checks']=[check(6,'word_count',0),check(6,'data_received_flag',0)]
    result['wrong_identifier']=p
    p=copy.deepcopy(base);p['events'].pop()
    p['checks']=[check(6,'word_count',15),check(6,'data_received_flag',0)]
    result['interrupted']=p
    p=copy.deepcopy(base);words=[0,1,0o37777,0o40000,0o77777]+list(range(5,16))
    for e,w in zip(p['events'][4:],words):e['value']=0o400000|(w<<2)
    for c,w in zip(p['checks'][:16],words):c['equals']=(w<<3)&0o777777
    result['signed_boundaries']=p
    p=copy.deepcopy(base)
    # Arm at 4.2; cancel via the original CLR/release/414 +30000 sequence
    # before presenting the identifier. No flight-memory writes.
    packets=[dict(e,at=round(e['at']+4,2)) for e in p['events'][3:]]
    p['events']=p['events'][:3]+[
        dict(at=5,computer='AGS',action='input',address=5,value=0o757777),
        dict(at=6.1,computer='AGS',action='input',address=5,value=0o777777),
        dict(at=7.2,computer='AGS',action='deda_buffer',address=0o414,value=30000)]+packets[:1]
    p['duration']=10
    p['checks']=[check(10,'receive_request',0),check(10,'initialize_flag',2**14),check(10,'word_count',0),check(10,'data_received_flag',0)]
    result['canceled']=p
    p=copy.deepcopy(base)
    # Explicitly re-arm through DEDA before a distinct second list.
    words=list(range(101,117))
    p['events'] += [
        dict(at=5.6,computer='AGS',action='input',address=5,value=0o757777),
        dict(at=6.7,computer='AGS',action='input',address=5,value=0o777777),
        dict(at=7.8,computer='AGS',action='deda_buffer',address=0o414,value=10000)]
    p['events'] += [dict(e,at=round(e['at']+3.6,2),value=e['value'] if i==0 else 0o400000|(words[i-1]<<2)) for i,e in enumerate(base['events'][3:])]
    p['duration']=10
    p['checks']=[dict(c,at=10) for c in base['checks']]
    for c,w in zip(p['checks'][:16],words):c['equals']=(w<<3)&0o777777
    result['rearmed_repeat']=p
    for name,p in result.items():p['name']='FP8 receiver '+name
    return result

def execute():
    reports={name:native_run(p) for name,p in cases().items()}
    return dict(passed=all(r['passed'] for r in reports.values()),cases=reports,
                full_navigation_initialization_validated=False)

if __name__=='__main__':
    import argparse
    a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);args=a.parse_args()
    r=execute();args.output.write_text(json.dumps(r,indent=2)+'\n')
    print({n:(v['passed'],v.get('error')) for n,v in r['cases'].items()})
    raise SystemExit(0 if r['passed'] else 1)
