"""Record cFS procedure execution with durable, hash-linked boundary evidence.

This is a procedure recorder, not a historical mission or a flight certification.
The console must already own the runtime and be initialized and paused.
"""
import argparse
import hashlib
import json
from pathlib import Path
import urllib.request
import uuid


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def validate_plan(plan):
    if not isinstance(plan,dict) or plan.get('schema')!=1:raise ValueError('Plan schema must be 1')
    for key in ('name','basis','session_id'):
        if not isinstance(plan.get(key),str) or not plan[key].strip():raise ValueError('Missing '+key)
    for key in ('initial_sequence','initial_revision'):
        if type(plan.get(key)) is not int or plan[key]<0:raise ValueError('Invalid '+key)
    phases=plan.get('phases')
    if not isinstance(phases,list) or not phases:raise ValueError('Nonempty phases required')
    names=set()
    from procedure_schedule import validate
    for phase in phases:
        if not isinstance(phase,dict) or not isinstance(phase.get('name'),str) or not phase['name'].strip() or phase['name'] in names:
            raise ValueError('Invalid or duplicate phase name')
        names.add(phase['name'])
        validate(phase.get('procedure'))
    return plan


class Console:
    def __init__(self,url):self.url=url.rstrip('/')
    def call(self,path,body=None):
        data=None if body is None else json.dumps(body,allow_nan=False).encode()
        request=urllib.request.Request(self.url+path,data,{'Content-Type':'application/json'})
        with urllib.request.urlopen(request,timeout=3700) as response:return json.load(response)


def execute(plan,output,console):
    """Never retry uncertain mutations. Always request pause after execution starts."""
    validate_plan(plan)
    output=Path(output)
    # Refuse to replace a prior run, including its incomplete evidence.
    with output.open('x',encoding='utf-8') as stream:
        previous='0'*64
        def record(kind,data):
            nonlocal previous
            row=dict(kind=kind,previous_sha256=previous,data=data)
            row['sha256']=digest(row);previous=row['sha256']
            stream.write(json.dumps(row,allow_nan=False)+'\n');stream.flush()
            import os
            os.fsync(stream.fileno())
        record('plan',plan)
        report=dict(procedure_execution_passed=False,historical_execution_verified=False,full_mission_validated=False)
        started=False
        try:
            state=console.call('/api/state');record('initial',state)
            if state.get('session_id')!=plan['session_id'] or state.get('sequence')!=plan['initial_sequence'] or state.get('revision')!=plan['initial_revision']:
                raise ValueError('Runtime changed since plan creation')
            if state.get('runtime')!='Linux cFS original engines' or not state.get('connected') or state.get('busy') or state.get('fault') or not state.get('all_computers_paused'):
                raise ValueError('Connected, healthy, idle paused runtime required')
            started=True
            for phase in plan['phases']:
                request=dict(command='procedure',procedure=phase['procedure'],request_id=str(uuid.uuid4()),session_id=state['session_id'],revision=state['revision'])
                record('request',dict(phase=phase['name'],command=request))
                receipt=console.call('/api/command',request);record('receipt',receipt)
                if not receipt.get('ok'):raise ValueError(receipt.get('error') or 'Procedure rejected')
                after=receipt['state']
                from procedure_schedule import tick
                if after.get('session_id')!=state['session_id'] or after.get('revision')!=state['revision']+1:
                    raise ValueError('Unexpected session or revision')
                if after.get('sequence')!=state['sequence']+tick(phase['procedure']['duration']):
                    raise ValueError('Procedure did not reach its exact final barrier')
                if not after.get('all_computers_paused') or after.get('fault') or not after.get('last_procedure',{}).get('passed'):
                    raise ValueError('Procedure did not finish with passing checks and paused computers')
                state=after
            report['procedure_execution_passed']=True
        except Exception as exc:
            report['error']=str(exc)
        finally:
            if started:
                try:
                    pause=console.call('/api/command',dict(command='pause_request'));record('pause',pause)
                    if not pause.get('state',{}).get('all_computers_paused'):
                        report['procedure_execution_passed']=False;report['pause_error']='Pause not confirmed'
                except Exception as exc:
                    report['procedure_execution_passed']=False;report['pause_error']=str(exc)
            record('result',report)
    return report


def inspect_trace(path):
    """Verify transport evidence integrity; hashes alone do not authenticate a run."""
    previous='0'*64;counts={};result=None;pending=False
    with Path(path).open(encoding='utf-8') as stream:
        for line in stream:
            row=json.loads(line)
            if not isinstance(row,dict):raise ValueError('Invalid evidence record')
            checksum=row.pop('sha256',None)
            if row.get('previous_sha256')!=previous or digest(row)!=checksum:raise ValueError('Broken evidence hash chain')
            previous=checksum;kind=row.get('kind')
            if result is not None:raise ValueError('Data after terminal result')
            if not counts and kind!='plan':raise ValueError('Plan must be first')
            if kind not in ('plan','initial','request','receipt','pause','result'):raise ValueError('Unknown record kind')
            if kind in ('plan','initial','pause') and counts.get(kind):raise ValueError('Duplicate singleton record')
            if kind=='initial' and counts!={'plan':1}:raise ValueError('Initial state must follow plan')
            if kind=='request':
                if pending or not counts.get('initial') or counts.get('pause'):raise ValueError('Invalid request order')
                pending=True
            if kind=='receipt':
                if not pending:raise ValueError('Receipt without request')
                pending=False
            counts[kind]=counts.get(kind,0)+1
            if kind=='result':
                result=row['data']
                if not isinstance(result,dict):raise ValueError('Invalid terminal result')
                if result.get('procedure_execution_passed') and (pending or not counts.get('receipt') or not counts.get('pause')):
                    raise ValueError('Incomplete successful execution')
    if result is None:raise ValueError('Truncated execution evidence')
    return dict(integrity_passed=True,authenticated=False,records=counts,terminal_sha256=previous,result=result,
                historical_execution_verified=False,full_mission_validated=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path);parser.add_argument('--output',type=Path)
    parser.add_argument('--verify',type=Path);parser.add_argument('--url',default='http://127.0.0.1:8094')
    args=parser.parse_args()
    try:
        if args.verify:report=inspect_trace(args.verify);passed=report['integrity_passed']
        else:
            if not args.plan or not args.output:parser.error('--plan and --output are required for execution')
            report=execute(json.loads(args.plan.read_text(encoding='utf-8')),args.output,Console(args.url));passed=report['procedure_execution_passed']
        print(json.dumps(report,indent=2));return 0 if passed else 1
    except (OSError,ValueError) as exc:print(str(exc));return 1


if __name__=='__main__':raise SystemExit(main())
