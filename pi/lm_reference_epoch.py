"""Verified clock portion of the independent 1972 landing simulation.

Calendar U.T., AGC TEPHEM, and the Universe simulator's separate EPOCH are
not interchangeable. This module initializes only the original AGC clock.
It does not establish vehicle orientation, ephemerides, or trajectory validity.
"""
from datetime import datetime
from decimal import Decimal
import hashlib
import json
from pathlib import Path
from agc_clock_initialization import clock_keys, read_snapshot, apply_clock_increment
from agc_p27 import apply_block

ROOT=Path(__file__).resolve().parent


def verify():
    data=json.loads((ROOT/'references/apollo17-landing-simulation-clock.json').read_text())
    source=ROOT/data['source']['file']
    if hashlib.sha256(source.read_bytes()).hexdigest()!=data['source']['sha256']:
        raise ValueError('Landing simulation source changed')
    t=data['tephem'];words=[int(w,8) for w in t['words_octal']]
    if len(words)!=3 or any(not 0<=w<0o40000 for w in words):raise ValueError('Noncanonical TEPHEM')
    decoded=sum(w*(1<<14)**(2-i) for i,w in enumerate(words))
    delta=datetime.fromisoformat(data['clock_zero']['calendar'])-datetime.fromisoformat(t['calendar_origin'])
    calculated=(delta.days*86400+delta.seconds)*100
    if decoded!=t['centiseconds'] or decoded!=calculated:raise ValueError('Clock-zero transcription mismatch')
    clock=data['clock_at_initial_state']
    if abs(Decimal(clock['centiseconds'])/100-Decimal(str(clock['setup_display_seconds'])))>Decimal(str(clock['setup_to_runtime_tolerance_seconds'])):
        raise ValueError('Setup/runtime source clocks disagree')
    return data


def initialize(session):
    """Original P27 loads TEPHEM; original V73 advances mission time in P00.

    The existing DSKY driver advances .3 s per key and 1 s at completion.
    Account for that transport time, then verify the actual hardware clock.
    No host TIME-register, PC, alignment-flag or erasable write is used.
    """
    data=verify()
    if session.program!='Luminary210':raise ValueError('Luminary210 reference required')
    t=data['tephem']
    loaded=apply_block(session,int(t['address_octal'],8),[int(w,8) for w in t['words_octal']])
    before=read_snapshot(session)
    duration_cs=30*len(clock_keys(0))+100
    target=data['clock_at_initial_state']['centiseconds']
    correction=target-before['centiseconds']['clock']-duration_cs
    update=apply_clock_increment(session,correction)
    after=read_snapshot(session)
    error=after['centiseconds']['clock']-target
    passed=loaded['passed'] and update['passed'] and abs(error)<=1 and after['centiseconds']['tephem']==t['centiseconds']
    result=dict(passed=passed,source=data['source'],target_clock_centiseconds=target,
                actual_clock_centiseconds=after['centiseconds']['clock'],error_centiseconds=error,
                tephem_load=loaded,clock_update=update,full_navigation_validated=False,
                historical_trajectory_validated=False,unresolved=data['unresolved'])
    if not passed:raise ValueError('Reference-clock initialization failed: '+str(result))
    return result


if __name__=='__main__':
    import argparse
    from original_runtime import OriginalSession
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new evidence filename')
    session=OriginalSession()
    try:
        session.command(dict(command='load',program='Luminary210'))
        session.command(dict(command='step',seconds=2))
        for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):session.command(dict(command='key',key=key))
        result=initialize(session)
        result['image_identity']=session.identity()
        a.output.write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps({k:result[k] for k in ('passed','target_clock_centiseconds','actual_clock_centiseconds','error_centiseconds')}))
    finally:session.close()
