"""Two-barrier original cFS recorder acceptance; synthetic, not historical flight."""
import argparse
import json
from pathlib import Path
from mission_execution import Console,execute,inspect_trace


def run(output,url):
    console=Console(url);state=console.call('/api/state')
    plan=dict(schema=1,name='Recorder Linux acceptance',basis='Synthetic two-barrier continuation; no historical initialization',
        session_id=state['session_id'],initial_sequence=state['sequence'],initial_revision=state['revision'],phases=[])
    for name in ('first barrier','second barrier'):
        plan['phases'].append(dict(name=name,procedure=dict(name=name,duration=.02,events=[],
            checks=[dict(at=.02,computer=computer,path=['paused'],equals=1) for computer in ('LM','CM','AGS','LVDC')])))
    report=execute(plan,output,console)
    report['trace']=inspect_trace(output)
    report['initial_sequence']=state['sequence']
    report['final_state']=console.call('/api/state')
    report['passed']=report['procedure_execution_passed'] and report['final_state']['sequence']==state['sequence']+2 and report['final_state']['all_computers_paused']
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--url',default='http://127.0.0.1:8094');a=p.parse_args()
    r=run(a.output,a.url);a.output.with_suffix('.json').write_text(json.dumps(r,indent=2)+'\n',encoding='utf-8')
    print('PASS' if r['passed'] else 'FAIL');raise SystemExit(0 if r['passed'] else 1)
