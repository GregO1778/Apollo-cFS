"""Final reference-simulation setup subset via original P27 and V73.

The source is an independent 1972 simulation, not measured flight telemetry.
This preserves later setup overrides and does not assert an alignment flag.
"""
import hashlib
import json
from pathlib import Path
from agc_state_units import decode
from agc_p27 import apply_block
from lm_reference_epoch import initialize as initialize_clock

ROOT=Path(__file__).resolve().parent


def verify():
    data=json.loads((ROOT/'references/apollo17-landing-simulation-load.json').read_text())
    if hashlib.sha256((ROOT/'references'/data['source_file']).read_bytes()).hexdigest()!=data['source_sha256']:
        raise ValueError('Independent landing source changed')
    def words(value):
        if any(not isinstance(w,str) or len(w)!=5 or any(c not in '01234567' for c in w) for w in value):
            raise ValueError('Canonical source octal words required')
        return [int(w,8) for w in value]
    matrix=words(data['matrix']['words_octal'])
    corroborating=json.loads((ROOT/'references/apollo17-navigation-subset.json').read_text())['sources']['LM']
    if hashlib.sha256((ROOT/'references'/corroborating['file']).read_bytes()).hexdigest()!=corroborating['sha256']:
        raise ValueError('Corroborating matrix source changed')
    if len(matrix)!=18 or matrix!=words(corroborating['matrix_words_octal']):
        raise ValueError('Final simulation matrix differs from reviewed flight-load matrix')
    rows=[[decode(matrix[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
    residual=max(abs(sum(rows[i][k]*rows[j][k] for k in range(3))-(i==j)) for i in range(3) for j in range(3))
    if residual>3e-8:raise ValueError('Reference matrix is not a quantized rotation')
    site=data['site_and_landing_time'];initial=words(site['initial_words_octal']);final=words(site['final_words_octal'])
    if len(initial)!=8 or len(final)!=8:raise ValueError('Complete RLS/TLAND subset required')
    for values,label in ((initial,'initial'),(final,'final')):
        if decode(values[6:],2**28)/100!=site[label+'_landing_time_seconds']:
            raise ValueError('Landing-time override transcription mismatch')
    state=words(data['lm_state_uplink']['words_octal'])
    if len(state)!=14 or data['lm_state_uplink']['identifier_octal']!='77775':
        raise ValueError('Moon-centered LM uplink required')
    epoch=decode(state[12:],2**28)/100
    if epoch!=data['lm_state_uplink']['epoch_seconds']:raise ValueError('Reference uplink epoch mismatch')
    return dict(source=data, matrix_words=matrix,matrix_rows=rows,orthogonality_residual=residual,
                site_time_words=final,state_words=state,
                site_m=[decode(final[i:i+2],2**27) for i in (0,2,4)],
                navigation_position_m=[decode(state[i:i+2],2**27) for i in (0,2,4)],
                navigation_velocity_m_s=[decode(state[i:i+2],3200) for i in (6,8,10)],
                navigation_epoch_seconds=epoch,landing_time_seconds=site['final_landing_time_seconds'])


def initialize(session):
    if session.program!='Luminary210':raise ValueError('Luminary210 required')
    if session.command(dict(command='state'))['pgns_initialization']['reference_matrix_valid']:
        raise ValueError('Reference subset loader requires an unaligned diagnostic computer')
    data=verify()
    def read(address,count):
        return [session.command(dict(command='memory',bank=a//0o400,address=a%0o400))['value']
                for a in range(address,address+count)]
    navigation_before=read(0o1626,14)
    results=[apply_block(session,0o1731,data['matrix_words']),
             apply_block(session,0o2020,data['site_time_words'])]
    clock=initialize_clock(session)
    state=session.command(dict(command='state'));init=state['pgns_initialization']
    checks=dict(matrix_retained=read(0o1731,18)==data['matrix_words'],
                final_site_time_retained=read(0o2020,8)==data['site_time_words'],
                future_uplink_not_applied=read(0o1626,14)==navigation_before,
                no_alignment_flag_invented=not init['reference_matrix_valid'],
                source_clock_reached=clock['passed'])
    report=dict(passed=all(checks.values()),checks=checks,reference=data,loads=results,clock=clock,
                full_navigation_validated=False,historical_trajectory_validated=False,
                physical_alignment_validated=False,future_uplink_applied=False,
                initial_navigation_state_loaded=False)
    if not report['passed']:raise ValueError('Final reference subset not retained: '+str(checks))
    return report


if __name__=='__main__':
    import argparse
    from original_runtime import OriginalSession
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new evidence path')
    session=OriginalSession()
    try:
        session.command(dict(command='load',program='Luminary210'))
        session.command(dict(command='step',seconds=2))
        for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):session.command(dict(command='key',key=key))
        r=initialize(session);r['image_identity']=session.identity()
        a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(dict(passed=r['passed'],checks=r['checks'])))
    finally:session.close()
