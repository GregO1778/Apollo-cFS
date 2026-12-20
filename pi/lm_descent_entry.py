"""Original Luminary P63 entry interlocks; no memory or validity-flag writes."""
import argparse,hashlib,json
from pathlib import Path
from navigation_initialization import run_native
from p27_inputs import KEYS
from procedure_schedule import validate
from original_runtime import decode_dsky, DIGITS

ROOT=Path(__file__).resolve().parent

def procedure(warm=False, aligned=False):
    if warm and aligned:raise ValueError('Choose one entry fixture')
    if aligned:
        from lm_star_alignment import procedure as alignment
        p=alignment();q=procedure();offset=p['duration']
        p['name']='Luminary P63 after synthetic P51 without mission loads'
        p['events'] += [{**e,'at':round(e['at']+offset,2)} for e in q['events']]
        p['duration']=round(offset+q['duration'],2)
        p['checks'] += alarm_checks(p['duration'],'21406',1)
        validate(p)
        return p
    events=[];now=100
    if warm:
        events.append(dict(at=2,computer='LM',action='input',address=0o30,value=0o37777 & ~0o20400))
        now+=5500
    def keys(text):
        nonlocal now
        for key in text:
            value=KEYS[{'R':'RSET','V':'VERB','N':'NOUN','E':'ENTER'}.get(key,key)]
            events.append(dict(at=now/50,computer='LM',action='input',address=0o15,value=value))
            now+=10
            events.append(dict(at=now/50,computer='LM',action='input',address=0o15,value=0))
            now+=5
        now+=150
    keys('RV37E00E');keys('V37E63E');now+=250;keys('V05N09E')
    result=dict(name='Luminary P63 rejection: '+('warm unaligned IMU' if warm else 'uninitialized IMU'),duration=now/50,
        events=events,checks=[dict(at=now/50,computer='LM',path=['state','pgns_initialization','reference_matrix_valid'],equals=0)])
    result['checks']=alarm_checks(now/50,'00220' if warm else '00210',0)
    validate(result)
    return result

def alarm_checks(at,alarm,valid):
    codes={digit:code for code,digit in DIGITS.items()}
    checks=[dict(at=at,computer='LM',path=['state','pgns_initialization','reference_matrix_valid'],equals=valid)]
    for row,text in ((8,' '+alarm[0]),(7,alarm[1:3]),(6,alarm[3:]),(9,'09'),(10,'05')):
        checks.append(dict(at=at,computer='LM',path=['state','relays',row],equals=(row<<11)|(codes[text[0]]<<5)|codes[text[1]]))
    for field in ('positive','negative','active'):
        checks.append(dict(at=at,computer='LM',path=['state','throttle',field],equals=0))
    return checks

def assess(report,warm=False,aligned=False):
    state=report.get('final_computers',{}).get('LM',{}).get('state',{})
    display=state.get('dsky') or decode_dsky(state.get('relays',[0]*16))
    alarm='21406' if aligned else ('00220' if warm else '00210')
    throttle=state.get('throttle',{})
    passed=bool(report.get('passed') and display.get('verb')=='05' and display.get('noun')=='09'
        and display.get('registers',[''])[0].strip()==alarm
        and state.get('pgns_initialization',{}).get('reference_matrix_valid')==int(aligned)
        and all(throttle.get(k)==0 for k in ('positive','negative','active')))
    return dict(passed=passed,procedure_passed=report.get('passed',False),display=display,
        expected_alarm_octal=alarm,
        reference_matrix_valid=state.get('pgns_initialization',{}).get('reference_matrix_valid'),
        flight_ready=False,full_mission_validated=False)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--warm',action='store_true')
    modes.add_argument('--aligned-unloaded',action='store_true')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--native',action='store_true')
    args=parser.parse_args();p=procedure(args.warm,args.aligned_unloaded)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(p,indent=2)+'\n',encoding='utf-8')
    if args.native:
        report=run_native({'procedure':p});report['entry_assessment']=assess(report,args.warm,args.aligned_unloaded);report['passed']=report['entry_assessment']['passed']
        report['source_sha256']={name:hashlib.sha256((ROOT/'original/programs/Luminary210'/name).read_bytes()).hexdigest() for name in ('THE_LUNAR_LANDING.agc','IMU_MODE_SWITCHING_ROUTINES.agc','LUNAR_LANDING_GUIDANCE_EQUATIONS.agc','ASSEMBLY_AND_OPERATION_INFORMATION.agc')}
        args.output.with_suffix('.native.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
        print(json.dumps(report['entry_assessment']))
        return 0 if report['passed'] else 1
    return 0

if __name__=='__main__':raise SystemExit(main())
