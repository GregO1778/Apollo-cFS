"""Compile explicit, physical-unit inputs for both pinned AGCs into P27 keys.

This initializes storage, not the IMU. No validity flags or emulator memory are
written. The same acceptance procedure runs against native engines or cFS.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from agc_initialization_profiles import profile
from agc_state_units import state_words, encode, decode
from p27_inputs import block_keys
from procedure_schedule import validate, resolve, tick

PROGRAMS = {'LM': 'Luminary210', 'CM': 'Artemis072'}
KEYS = {'VERB':17, 'ENTER':28, 'RSET':18, '0':16, **{str(i):i for i in range(1,10)}}


def exact(value, keys, label):
    if not isinstance(value, dict) or set(value) != set(keys):
        raise ValueError(label + ' has missing or unexpected fields')


def matrix_words(matrix):
    if not isinstance(matrix, list) or len(matrix) != 3 or any(
        not isinstance(row, list) or len(row) != 3 for row in matrix):
        raise ValueError('Reference matrix must have three rows of three numbers')
    if any(type(x) not in (int, float) or not math.isfinite(x) or abs(x)>1
           for row in matrix for x in row):
        raise ValueError('Reference matrix entries must be finite numbers in [-1,1]')
    for i in range(3):
        for j in range(3):
            # Allow the rounding residual of an already encoded AGC matrix.
            # One coefficient quantum is 2^-27; this is not a calibration fit.
            if abs(sum(matrix[i][k]*matrix[j][k] for k in range(3))-(i==j)) > 1e-7:
                raise ValueError('Reference matrix must be orthonormal')
    a,b,c=matrix
    determinant=(a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+
                 a[2]*(b[0]*c[1]-b[1]*c[0]))
    if abs(determinant-1)>1e-7:
        raise ValueError('Reference matrix must be a proper rotation, not a reflection')
    # P27 REFSMMAT is stored at half unit scale (B-1); +1 = 20000,00000.
    pairs=[encode(x,2) for row in matrix for x in row]
    return dict(words=[w for pair in pairs for w in pair],
                decoded_rows=[[decode(pairs[3*i+j],2) for j in range(3)] for i in range(3)],
                quantization_step=2/(1<<28), physical_alignment_validated=False)


def compile_inputs(config):
    exact(config, ('name','provenance','reference_frame','epoch_definition','computers'), 'Initialization')
    for key in ('name','provenance','epoch_definition'):
        if not isinstance(config[key],str) or not config[key].strip() or len(config[key])>2000:
            raise ValueError(key+' must be nonempty text of at most 2000 characters')
    if config['reference_frame'] not in ('agc_reference_inertial','explicit_transforms'):
        raise ValueError('Use agc_reference_inertial inputs or explicit_transforms')
    exact(config['computers'], PROGRAMS, 'Computers')
    events=[];checks=[];encodings={};ends=[]
    for computer,program in PROGRAMS.items():
        supplied=config['computers'][computer]
        exact(supplied, ('program','reference_matrix','states'), computer)
        if supplied['program']!=program:raise ValueError('Pinned program mismatch for '+computer)
        exact(supplied['states'], ('LM','CSM'), computer+' states')
        p=profile(program);matrix=matrix_words(supplied['reference_matrix'])
        vectors={}
        for vehicle,values in supplied['states'].items():
            if config['reference_frame']=='explicit_transforms':
                from navigation_coordinates import transform_state
                values=transform_state(values)
            exact(values, ('position_m','velocity_m_s','epoch_seconds','sphere'), vehicle+' vector')
            vectors[vehicle]=state_words(**values)
        encodings[computer]=dict(program=program,reference_matrix=matrix,states=vectors)
        current=100
        def keys(sequence):
            nonlocal current
            for key in sequence:
                for offset,value in ((0,KEYS[key]),(10,0)):
                    events.append(dict(at=(current+offset)/50,computer=computer,
                                       action='input',address=0o15,value=value))
                current+=15
            current+=50
        def check(field,expected):
            path=['state','pgns_initialization',field]
            values=enumerate(expected) if isinstance(expected,list) else [(None,expected)]
            for i,value in values:
                checks.append(dict(at=current/50,computer=computer,
                    path=path+([] if i is None else [i]),equals=value))
        keys(['RSET','VERB','3','7','ENTER','0','0','ENTER'])
        keys(block_keys(p['matrix'],matrix['words']))
        check('reference_matrix',matrix['words']);check('reference_matrix_valid',0)
        for vehicle in ('LM','CSM'):
            vector=vectors[vehicle]
            identifier=2 if vector['sphere']=='moon' else 1
            if vehicle=='LM':identifier=0o77777-identifier
            keys(block_keys(p['request'],[identifier]+vector['words']))
            check('lm_state_vector' if vehicle=='LM' else 'csm_state_vector',vector['words'])
            check('update_request',0)
        # Repeat all stored values at completion: a later update must not corrupt
        # the earlier vector or reference matrix.
        check('reference_matrix',matrix['words'])
        for vehicle in ('LM','CSM'):
            check('lm_state_vector' if vehicle=='LM' else 'csm_state_vector',vectors[vehicle]['words'])
        check('reference_matrix_valid',0)
        ends.append(current)
    procedure=dict(name=config['name'],duration=max(ends)/50,
                   events=sorted(events,key=lambda e:(e['at'],e['computer'])),
                   checks=sorted(checks,key=lambda e:(e['at'],e['computer'])))
    validate(procedure)
    return dict(procedure=procedure,encodings=encodings,input=config,
                full_navigation_initialization_validated=False,full_mission_validated=False,
                scope='P27 storage initialization in both AGCs; alignment, ephemeris and mission validity unestablished')


def compile_bytes(raw):
    config=json.loads(raw,parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Nonfinite JSON')))
    result=compile_inputs(config)
    result['input_text']=raw.decode('utf-8')
    result['input_sha256']=hashlib.sha256(raw).hexdigest()
    result['procedure_text']=procedure_bytes(result).decode('utf-8')
    result['procedure_sha256']=hashlib.sha256(procedure_bytes(result)).hexdigest()
    return result


def verify_record(procedure_raw, record_raw):
    """Verify export integrity before opening a runtime connection.

    Hashes establish consistency, not independent historical authenticity.
    """
    record=json.loads(record_raw)
    if not isinstance(record,dict) or not isinstance(record.get('input_text'),str):
        raise ValueError('Initialization record needs its exact input text')
    expected=compile_bytes(record['input_text'].encode('utf-8'))
    if record!=expected or procedure_raw!=procedure_bytes(expected):
        raise ValueError('Initialization procedure or record differs from its compiled inputs')
    return dict(input_sha256=expected['input_sha256'],
                procedure_bytes_sha256=expected['procedure_sha256'],
                initialization_record_sha256=hashlib.sha256(record_raw).hexdigest(),
                historical_provenance_validated=False)


def procedure_bytes(bundle):
    return (json.dumps(bundle['procedure'],indent=2)+'\n').encode('utf-8')


def run_native(bundle, capture_checkpoints=False):
    import copy
    from original_runtime import OriginalSession
    if type(capture_checkpoints) is not bool:raise ValueError('Checkpoint capture must be boolean')
    procedure=bundle['procedure'];validate(procedure)
    sessions={};states={}
    report=dict(passed=False,full_mission_validated=False,checks=[],
                input_sha256=bundle.get('input_sha256'),images={})
    if capture_checkpoints:report['observations']=[]
    try:
        for computer,program in PROGRAMS.items():
            session=OriginalSession();sessions[computer]=session
            states[computer]={'state':session.command({'command':'load','program':program})}
            report['images'][computer]=session.identity()
        events={};checks={}
        for e in procedure['events']:events.setdefault(tick(e['at']),[]).append(e)
        for c in procedure['checks']:checks.setdefault(tick(c['at']),[]).append(c)
        previous=0
        for boundary in sorted(set(events)|set(checks)|{tick(procedure['duration'])}):
            remaining=boundary-previous
            while remaining:
                step=min(remaining,500)
                for computer,session in sessions.items():
                    states[computer]={'state':session.command({'command':'synchronize' if capture_checkpoints else 'step','seconds':step/50})}
                remaining-=step
            if capture_checkpoints and boundary in checks:
                report['observations'].append(dict(at=boundary/50,computers=copy.deepcopy(states)))
            for check in checks.get(boundary,[]):
                actual=resolve(states[check['computer']],check['path'])
                passed=type(actual) is type(check['equals']) and actual==check['equals']
                report['checks'].append({**check,'actual':actual,'passed':passed})
                if not passed:raise ValueError('Native acceptance check failed: '+str(check))
            for event in events.get(boundary,[]):
                if event['action']=='input':
                    command={'command':'input','channel':event['address'],'value':event['value']}
                elif event['action']=='input_bit':
                    command={'command':'input_bit','channel':event['address']&511,'bit':event['address']>>9,'level':event['value']}
                elif event['action']=='optics_batch':
                    command={'command':'optics','axis':'shaft' if event['address']==0o36 else 'trunnion','counts':event['value']}
                else:raise ValueError('Unsupported native initialization input')
                sessions[event['computer']].command(command)
            previous=boundary
        report['passed']=True
        report['final_computers']=states
    except Exception as exc:report['error']=str(exc)
    finally:
        report["final_computers"]=states
        for session in sessions.values():session.close()
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--native',action='store_true',help='Also execute against fresh isolated native AGCs')
    args=parser.parse_args()
    try:bundle=compile_bytes(args.input.read_bytes())
    except (ValueError,TypeError) as exc:parser.error(str(exc))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_bytes(procedure_bytes(bundle))
    args.output.with_suffix('.provenance.json').write_text(json.dumps(bundle,indent=2)+'\n',encoding='utf-8')
    if args.native:
        result=run_native(bundle)
        args.output.with_suffix('.native.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
        print('PASS' if result['passed'] else 'FAIL: '+result.get('error','Unknown'))
        return 0 if result['passed'] else 1
    print('Both-AGC P27 procedure exported; physical alignment remains unvalidated')
    return 0


if __name__=='__main__':raise SystemExit(main())
