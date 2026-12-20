"""Replay original native and cFS selector evidence through the FCC bank interface.

This is recorded-command replay, not a new closed-loop flight run. Bank gains
are deliberately synthetic, distinct values to expose incorrect selection.
"""
import argparse,copy,hashlib,json
from pathlib import Path
from saturn_fcc import FlightControlComputer
from saturn_fcc_selectors import FccSelectors


def configuration():
    banks={}
    for n in range(4):
        banks[str(n)]={axis:dict(attitude_gain=float(n+1),rate_gain_s=0.,attitude_sections=[],rate_sections=[])
                       for axis in ('roll','pitch','yaw')}
    return dict(banks=banks,initial_bank='0',state_on_select='retain',provenance='Synthetic distinct gains for selector acceptance only')


def replay(events):
    fcc=FlightControlComputer(configuration());link=FccSelectors(fcc,{1:'1',2:'2',3:'3'})
    responses=[]
    for event in events:
        target=event['cycle']*168/2048000
        while target-fcc.seconds>.020000001:fcc.step(.02,[.001,.002,.003],[0,0,0])
        if target>fcc.seconds:fcc.step(target-fcc.seconds,[.001,.002,.003],[0,0,0])
        point=link.consume(event,target)
        if point is not None:
            # Independent gain/output check on a copy leaves exact stream time intact.
            probe=copy.deepcopy(fcc)
            output=probe.step(.001,[.001,.002,.003],[0,0,0])
            expected=[(point+1)*x for x in (.001,.002,.003)]
            if output!=expected:raise ValueError('Selected FCC drive differs from independent gain check')
            responses.append(dict(point=point,cycle=event['cycle'],output=output))
    if [r['point'] for r in responses]!=[1,2,3]:raise ValueError('Original stream must exercise all three switch points')
    return dict(selectors=link.snapshot(),fcc=fcc.snapshot(),responses=responses)


def run(native_path,cfs_path):
    paths=[Path(native_path),Path(cfs_path)]
    identity={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    native=json.loads(paths[0].read_text())['events'];cfs=json.loads(paths[1].read_text())
    if native!=cfs:raise ValueError('Native/cFS original selector evidence differs')
    a=replay(native);b=replay(cfs)
    if a!=b:raise ValueError('Native/cFS FCC replay differs')
    return dict(passed=True,matched_events=len(native),result=a,source_sha256=identity,
                execution='recorded original command replay',full_flight_validated=False,flight_calibration_verified=False)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--native',type=Path,required=True)
    p.add_argument('--cfs-events',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();r=run(a.native,a.cfs_events);a.output.write_text(json.dumps(r,indent=2)+'\n')
    print('PASS:',r['matched_events'],'original commands; all three FCC switch points and drive responses')
