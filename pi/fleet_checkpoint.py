"""Versioned deterministic fleet continuation, never a raw CPU-memory dump."""
import copy,hashlib,json,math,platform,sys
from collections import deque
from fractions import Fraction
from pathlib import Path

SCHEMA='apollo-fleet-replay-v1'
REPLAY_COMMANDS={'step','run','key','deda','vehicle','navigation','attitude','separate','input','procedure','pause'}
MAX_BYTES=900000
MAX_OPERATIONS=2000

def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()

def structural(value):
    """Include pending queues and private model accumulators without executing data."""
    if value is None or type(value) in (str,int,bool):return value
    if type(value) is float:
        if not math.isfinite(value):raise ValueError('Nonfinite checkpoint state')
        return {'float_hex':value.hex()}
    if isinstance(value,Fraction):return {'fraction':[value.numerator,value.denominator]}
    if isinstance(value,dict):
        return {'mapping':sorted([[structural(k),structural(v)] for k,v in value.items()],key=lambda x:json.dumps(x[0],sort_keys=True))}
    if isinstance(value,(list,tuple,deque)):
        return {'type':type(value).__name__,'items':[structural(v) for v in value]}
    if hasattr(value,'__dict__'):
        return {'class':type(value).__module__+'.'+type(value).__qualname__,'fields':structural(vars(value))}
    raise ValueError('Unsupported checkpoint state type: '+type(value).__name__)

def capture(console):
    computers={}
    for name,s in console.bridge.states.items():
        # Scheduler ticks and command receipts depend on wall time / observation.
        # CPU clocks, flight state and peripheral data are retained.
        computers[name]={k:copy.deepcopy(v) for k,v in s.items() if k not in
                         ('scheduler_ticks','command_count','last_operation','last_address','last_value','input_read')}
    return dict(sequence=console.sequence,computers=computers,
                coupling=structural(dict(vehicle=console.vehicle,vehicle_started_at=console.vehicle_started_at,
                    navigation=console.link,common_zero=console.zero,attitude=console.attitude)))

def runtime_identity(runtime,app=None):
    runtime=Path(runtime).resolve();app=Path(app or Path(__file__).parent)
    if not (runtime/'core-cpu1').is_file():raise ValueError('Installed cFS runtime required')
    files=[runtime/'core-cpu1']+sorted(p for p in (runtime/'cf').rglob('*') if p.is_file())
    hashes={'runtime/'+p.relative_to(runtime).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    hashes.update({'controller/'+p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(app.glob('*.py'))})
    return dict(files=hashes,machine=platform.machine(),system=platform.system(),python=list(sys.version_info[:3]))

def make(identity,origin,operations,expected):
    if not identity or origin is None:raise ValueError('Checkpoint needs an identified runtime connected at pristine zero state')
    if len(operations)>MAX_OPERATIONS:raise ValueError('Checkpoint operation limit exceeded')
    body=dict(schema=SCHEMA,identity=identity,origin=origin,operations=operations,expected=expected,
              method='deterministic replay from pristine engines',binary_memory_snapshot=False)
    result=dict(body=copy.deepcopy(body),sha256=digest(body))
    if len(json.dumps(result,allow_nan=False).encode())>MAX_BYTES:raise ValueError('Checkpoint exceeds replay size limit')
    return result

def validate(bundle,identity):
    if not isinstance(bundle,dict) or set(bundle)!={'body','sha256'}:raise ValueError('Invalid checkpoint envelope')
    if len(json.dumps(bundle,allow_nan=False).encode())>MAX_BYTES:raise ValueError('Checkpoint exceeds replay size limit')
    body=bundle['body']
    if not isinstance(body,dict) or body.get('schema')!=SCHEMA or digest(body)!=bundle['sha256']:
        raise ValueError('Checkpoint integrity or schema mismatch')
    if not identity or body.get('identity')!=identity:raise ValueError('Checkpoint runtime or controller identity mismatch')
    operations=body.get('operations')
    if not isinstance(operations,list) or len(operations)>MAX_OPERATIONS:raise ValueError('Invalid checkpoint operations')
    for row in operations:
        if not isinstance(row,dict) or set(row)!={'command','state_hash'}:raise ValueError('Invalid replay row')
        c=row['command']
        if not isinstance(c,dict) or c.get('command') not in REPLAY_COMMANDS:raise ValueError('Unsupported replay operation')
        if any(k in c for k in ('revision','session_id','request_id')):raise ValueError('Replay must not contain session credentials')
        if not isinstance(row['state_hash'],str) or len(row['state_hash'])!=64:raise ValueError('Invalid replay state hash')
    return copy.deepcopy(body)
