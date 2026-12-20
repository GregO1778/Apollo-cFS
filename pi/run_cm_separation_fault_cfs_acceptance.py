"""Deterministic CM/SM crew circuit faults; original Artemis, not P62 guidance."""
import argparse,json
from pathlib import Path
from original_runtime import Computer
from c1_cfs_powered import CfsLmComputer
from csm_mass_properties import vehicle
from cm_entry_configuration import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from csm_separation import CsmSeparation
from run_csm_rcs_cfs_acceptance import feedback
from run_lm_reference_clock_cfs_acceptance import run as isolated


def execute(c,failed,unpowered):
    cm=configuration();full=vehicle()
    for k in ('mu_m3_s2','radius_m','gravity','position_m','velocity_m_s'):full[k]=cm[k]
    p=CsmRcsVehicle(full)
    circuits={str(n):dict(powered=n not in unpowered,failed=n in failed,delay_s=.05 if n==1 else .03) for n in (1,2)}
    s=CsmSeparation(cm,distance_m=3.,delay_s=.05,impulse_n_s=300.,provenance='Explicit engineering circuit fixture, not flight-calibrated',circuits=circuits)
    c.command(dict(command='wire_enable'));s.command(p,1);rows_all=[]
    for n in range(6):
        if n==1:s.command(p,2)
        start=p.seconds;c.advance(.02,ceil_boundary=True)
        rows=c.command(dict(command='wire_drain'))['frames'];rows_all.extend(rows)
        p=s.propagate(p,rows,c.lib.cpu_cycles(),float(c.hz))
        def pulse(a,k):
            if c.lib.cpu_pulse(a,k):raise ValueError('Sensor pulse rejected')
        feedback(p,p.seconds-start,pulse)
    expected=any(n not in failed and n not in unpowered for n in (1,2))
    return dict(passed=(s.released is not None)==expected,plant=p.snapshot(),release=s.record,
        released_body=s.released.snapshot() if s.released else None,circuits=s.circuit_events,frames=rows_all,cycles=c.lib.cpu_cycles())


def run(runtime,build,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False);results={}
    for name,failed,unpowered in [('healthy',(),()),('backup',(1,),()),('unpowered_primary',(),(1,)),('both_failed',(1,2),())]:
        def acceptance(lm):
            a=execute(Computer('Artemis072'),failed,unpowered);b=execute(CfsLmComputer(lm.bridge,'CM'),failed,unpowered)
            comparisons={k:a[k]==b[k] for k in a}
            return dict(passed=a['passed'] and b['passed'] and all(comparisons.values()),comparisons=comparisons,native=a,cfs=b)
        results[name]=isolated(runtime,output/name,acceptance,'separation_circuits',build,prepare=False)
    r=dict(passed=all(v['passed'] for v in results.values()),cases=results,full_category_c3_complete=False,historical_separation_validated=False)
    (output/'summary.json').write_text(json.dumps(r,indent=2)+'\n');return r

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('runtime','build','output'):p.add_argument('--'+k,required=True)
    a=p.parse_args();r=run(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'])));raise SystemExit(not r['passed'])
