"""Original P27 contiguous updates via DSKY, with read-only memory verification.

Reference: Luminary210 UPDATE_PROGRAM.agc pp. 1383-1393. This transports
explicit octal words; it neither derives flight loads nor establishes alignment.
"""
import argparse
import json
from pathlib import Path
from original_runtime import OriginalSession, KEYS
from agc_state_units import state_words
from p27_inputs import block_keys
from agc_initialization_profiles import profile


def apply_physical_state(session,vehicle,position_m,velocity_m_s,epoch_seconds,sphere='moon'):
    encoded=state_words(position_m,velocity_m_s,epoch_seconds,sphere)
    loaded=apply_state_vector(session,vehicle,encoded['words'],sphere)
    return {**loaded,'physical_encoding':encoded}


def apply_block(session,address,words,commit=True):
    keys=block_keys(address,words,commit)
    state=session.command({'command':'state'})
    if state.get('kind')!='agc' or state.get('dsky',{}).get('program')!='00':
        raise ValueError('P27 loader requires an AGC displaying P00')
    def read():
        return [session.command({'command':'memory','bank':a//0o400,'address':a%0o400})['value']
                for a in range(address,address+len(words))]
    before=read()
    for key in keys:session.command({'command':'key','key':key})
    final=session.command({'command':'step','seconds':1})
    actual=read();expected=words if commit else before
    result=dict(address_octal=format(address,'04o'),before=before,expected=expected,
                actual=actual,committed=commit,passed=actual==expected and final['dsky']['program']=='00',
                final_display=final['dsky'],input_path='original DSKY/P27/V71; no host memory writes')
    if not result['passed']:raise ValueError('P27 verification failed: '+json.dumps(result))
    return result


def matrix_bench(program='Luminary210'):
    session=OriginalSession()
    try:
        session.command({'command':'load','program':program})
        session.command({'command':'step','seconds':2})
        for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):
            session.command({'command':'key','key':key})
        words=[0o20000 if i in (0,8,16) else 0 for i in range(18)]
        # Matrix address is image-specific; FLAGWRD3=77 and REFSMBIT=10000
        # agree in both independently checked pinned symbol tables.
        cancelled=apply_block(session,profile(program)['matrix'],words,commit=False)
        loaded=apply_block(session,profile(program)['matrix'],words)
        flag=session.command({'command':'memory','address':0o77})['value']
        return dict(passed=cancelled['passed'] and loaded['passed'] and not flag&0o10000,
                    image_identity=session.identity(),cancelled=cancelled,loaded=loaded,
                    reference_matrix_valid=bool(flag&0o10000),flagword3_octal=format(flag,'05o'),
                    synthetic_identity_matrix=True,flight_alignment_validated=False,
                    full_navigation_initialization_validated=False,full_mission_validated=False)
    finally:session.close()


def apply_state_vector(session, vehicle, words, sphere='moon'):
    """Load a raw 14-word vector into a pinned AGC's permanent LM or CSM store.

    Words contain position (6), velocity (6), epoch (2), already encoded in
    the flight program's scaling. This function does not invent mission values.
    """
    if vehicle not in ('LM','CSM') or sphere not in ('moon','earth'):
        raise ValueError('Choose LM/CSM and moon/earth sphere')
    if not isinstance(words,list) or len(words)!=14:
        raise ValueError('State vector needs 14 position, velocity and epoch words')
    identifier=2 if sphere=='moon' else 1
    if vehicle=='LM':identifier=0o77777-identifier
    keys=block_keys(0o1501,[identifier]+words)
    state=session.command({'command':'state'})
    addresses=profile(session.program)
    if state.get('dsky',{}).get('program')!='00':
        raise ValueError('State-vector loader requires P00')
    def read(which):
        return [session.command({'command':'memory','bank':3,'address':addresses[which]%0o400+i})['value']
                for i in range(14)]
    other='CSM' if vehicle=='LM' else 'LM'
    before_other=read(other)
    for key in keys:session.command({'command':'key','key':key})
    final=session.command({'command':'step','seconds':1})
    actual=read(vehicle);after_other=read(other)
    pending=session.command({'command':'memory','bank':3,'address':0o101})['value']
    result=dict(vehicle=vehicle,sphere=sphere,identifier_octal=format(identifier,'05o'),
                actual=actual,expected=words,other_vehicle_unchanged=after_other==before_other,
                update_request_cleared=pending==0,final_display=final['dsky'],
                passed=actual==words and after_other==before_other and pending==0 and final['dsky']['program']=='00',
                mission_values_validated=False)
    if not result['passed']:raise ValueError('P27 state-vector verification failed: '+json.dumps(result))
    return result


def state_vector_bench(program='Luminary210'):
    session=OriginalSession()
    try:
        session.command({'command':'load','program':program})
        session.command({'command':'step','seconds':2})
        for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):
            session.command({'command':'key','key':key})
        lm=[0o10000,0,0,0,0,0,0,0,0o1000,0,0,0,0,0]
        csm=[0o11000,0,0,0,0,0,0,0,0o1100,0,0,0,0,0]
        reports=[apply_state_vector(session,'LM',lm),apply_state_vector(session,'CSM',csm)]
        return dict(passed=all(r['passed'] for r in reports),updates=reports,
                    image_identity=session.identity(),synthetic_word_transport=True,
                    full_navigation_initialization_validated=False,full_mission_validated=False)
    finally:session.close()


def matrix_procedure():
    """Same original key sequence for the paused-barrier cFS controller."""
    words=[0o20000 if i in (0,8,16) else 0 for i in range(18)]
    keys=['RSET','VERB','3','7','ENTER','0','0','ENTER']+block_keys(0o1731,words)
    events=[]
    for i,key in enumerate(keys):
        tick=100+i*15
        for offset,value in ((0,KEYS[key]),(10,0)):
            events.append(dict(at=(tick+offset)/50,computer='LM',action='input',address=0o15,value=value))
    end=(100+len(keys)*15+50)/50
    checks=[dict(at=end,computer='LM',path=['state','pgns_initialization','reference_matrix',i],equals=w)
            for i,w in enumerate(words)]
    checks.append(dict(at=end,computer='LM',path=['state','pgns_initialization','reference_matrix_valid'],equals=0))
    return dict(name='Original Luminary P27 synthetic matrix load; flight alignment remains false',
                duration=end,events=events,checks=checks)


def state_vector_procedure():
    vectors={'lm_state_vector':[0o10000,0,0,0,0,0,0,0,0o1000,0,0,0,0,0],
             'csm_state_vector':[0o11000,0,0,0,0,0,0,0,0o1100,0,0,0,0,0]}
    events=[];start=100
    groups=[['RSET','VERB','3','7','ENTER','0','0','ENTER'],
            block_keys(0o1501,[0o77775]+vectors['lm_state_vector']),
            block_keys(0o1501,[2]+vectors['csm_state_vector'])]
    for keys in groups:
        for key in keys:
            for offset,value in ((0,KEYS[key]),(10,0)):
                events.append(dict(at=(start+offset)/50,computer='LM',action='input',address=0o15,value=value))
            start+=15
        start+=50
    end=start/50
    checks=[dict(at=end,computer='LM',path=['state','pgns_initialization',field,i],equals=w)
            for field,words in vectors.items() for i,w in enumerate(words)]
    checks.append(dict(at=end,computer='LM',path=['state','pgns_initialization','update_request'],equals=0))
    return dict(name='Original Luminary P27 synthetic LM and CSM vector transport; not mission initialization',
                duration=end,events=events,checks=checks)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',default='validation/p27-matrix-bench.json')
    parser.add_argument('--cfs-procedure',action='store_true',help='Export hardware-key schedule instead of running the native bench')
    parser.add_argument('--state-vectors',action='store_true',help='Test original LM and CSM state-vector storage inside Luminary')
    args=parser.parse_args()
    result=(state_vector_procedure() if args.state_vectors else matrix_procedure()) if args.cfs_procedure else state_vector_bench() if args.state_vectors else matrix_bench()
    Path(args.output).write_text(json.dumps(result,indent=2)+'\n')
    print('Procedure exported' if args.cfs_procedure else 'PASS' if result['passed'] else 'FAIL')
    raise SystemExit(0 if args.cfs_procedure or result['passed'] else 1)
