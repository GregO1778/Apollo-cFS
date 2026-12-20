"""Independent two-body oracle for the fixed synthetic V47 acceptance fixture.

This does not replace original navigation or establish historical fidelity.
Tolerances are one transmitted-word resolution, not fitted trajectory errors.
"""
import hashlib,json,math
from pathlib import Path
from agc_state_units import decode_arithmetic

ROOT=Path(__file__).resolve().parent
CONSTANTS_SHA256='f36c5e1aaec6b2c6489b1f49fa8d5a8bdd1b2f0003687db915d2c20d7b0d6b66'
MU=4.902778e12 # CONTROLLED_CONSTANTS: 4.902778e8 m^3/cs^2, converted to seconds.
POSITION_RESOLUTION_M=512*.3048
VELOCITY_RESOLUTION_M_S=.5*.3048

def propagate(initial,seconds,step=.25):
    if len(initial)!=6 or not all(math.isfinite(x) for x in initial):
        raise ValueError('Six finite initial components required')
    if not math.isfinite(seconds) or not 0<=seconds<=1000 or not 0<step<=1:
        raise ValueError('Unsupported synthetic propagation interval')
    y=list(initial)
    if not seconds:return y
    count=math.ceil(seconds/step);h=seconds/count
    def derivative(q):
        radius=math.sqrt(sum(x*x for x in q[:3]))
        if radius<1e6:raise ValueError('Outside this lunar orbital fixture')
        return q[3:]+[-MU*x/radius**3 for x in q[:3]]
    for _ in range(count):
        a=derivative(y)
        b=derivative([x+h*k/2 for x,k in zip(y,a)])
        c=derivative([x+h*k/2 for x,k in zip(y,b)])
        d=derivative([x+h*k for x,k in zip(y,c)])
        y=[x+h*(ka+2*kb+2*kc+kd)/6 for x,ka,kb,kc,kd in zip(y,a,b,c,d)]
    return y

def assess(report, initialization_bytes=None, *, body_to_inertial=None):
    try:
        from v47_navigation import procedure
        from v47_cfs_acceptance import format_expected,signed18
        raw=(ROOT/'original/programs/Luminary210/CONTROLLED_CONSTANTS.agc').read_bytes()
        if hashlib.sha256(raw).hexdigest()!=CONSTANTS_SHA256:
            raise ValueError('Pinned lunar constants changed')
        p=procedure(initialization_bytes, body_to_inertial=body_to_inertial)
        if report['procedure_sha256']!=hashlib.sha256(json.dumps(p,sort_keys=True).encode()).hexdigest():
            raise ValueError('Not the independently specified synthetic fixture')
        if not report['passed'] or not report['transfer_assessment']['passed']:
            raise ValueError('Original transfer must pass first')
        words=report['transfer_assessment']['received']
        epoch=format_expected(words)['epoch_seconds']
        proceed=[e['at'] for e in p['events'] if e['computer']=='LM' and e['action']=='input' and e['address']==0o32 and e['value']==0o57777][-1]
        if not proceed<=epoch<=proceed+1:
            raise ValueError('Transferred epoch outside original V47 calculation window')
        state=report['final_computers']['LM']['state']['pgns_initialization']
        if state['reference_matrix_valid']!=1:raise ValueError('Original alignment is not valid')
        matrix=state['reference_matrix']
        m=[[decode_arithmetic(matrix[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
        source=(ROOT/'scenarios/dual-agc-initialization.json').read_bytes() if initialization_bytes is None else initialization_bytes
        cfg=json.loads(source)['computers']['LM']['states']
        results={}
        for name,offset in (('LM',0),('CSM',8)):
            init=cfg[name]
            if init['sphere']!='moon' or init['epoch_seconds']!=0:raise ValueError('Unexpected initial epoch/sphere')
            y0=init['position_m']+init['velocity_m_s']
            fine=propagate(y0,epoch,.25);coarse=propagate(y0,epoch,.5)
            convergence=max(abs(a-b) for a,b in zip(fine,coarse))
            expected=[sum(m[i][j]*fine[k+j] for j in range(3)) for k in (0,3) for i in range(3)]
            actual=[signed18(w)*64*.3048 for w in words[offset:offset+3]]
            actual += [signed18(w)/16*.3048 for w in words[offset+4:offset+7]]
            error=[a-b for a,b in zip(actual,expected)]
            tolerance=[POSITION_RESOLUTION_M]*3+[VELOCITY_RESOLUTION_M_S]*3
            results[name]=dict(passed=convergence<1e-4 and all(abs(e)<=t for e,t in zip(error,tolerance)),
                expected=expected,actual=actual,error=error,tolerance=tolerance,
                integration_convergence=convergence)
        return dict(passed=all(x['passed'] for x in results.values()),vehicles=results,
                    epoch_seconds=epoch,constants_sha256=CONSTANTS_SHA256,
                    scope='Independent two-body propagation and REFSMMAT rotation for this synthetic fixture only',
                    historical_trajectory_validated=False)
    except (KeyError,ValueError,TypeError,IndexError) as exc:return dict(passed=False,error=str(exc))
