"""Continuous CM/SM release and autonomous SM disposal with original Artemis feedback.

These are crew electrical-interface cases, not original P62 mission execution.
"""
import argparse
import json
import math
from pathlib import Path
from original_runtime import Computer
from c1_cfs_powered import CfsLmComputer
from csm_mass_properties import vehicle
from cm_entry_configuration import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from csm_separation import CsmSeparation
from sm_disposal import estimate
from run_csm_rcs_cfs_acceptance import feedback
from run_lm_reference_clock_cfs_acceptance import run as isolated

CASES=('nominal','backup','both_failed')

def execute(c,case):
    if case not in CASES:raise ValueError('Known power interruption case required')
    cm=configuration();full=vehicle()
    for key in ('mu_m3_s2','radius_m','gravity','position_m','velocity_m_s'):full[key]=cm[key]
    p=CsmRcsVehicle(full);mass=p.snapshot()['mass_kg']
    circuits={str(n):dict(powered=case!='startup_restore',failed=case=='both_failed' or (case=='backup' and n==1),delay_s=.05 if n==1 else .03) for n in (1,2)}
    s=CsmSeparation(cm,distance_m=3.,delay_s=.05,impulse_n_s=300.,
        provenance='Estimated redundant crew separation circuit and mechanical impulse',circuits=circuits,disposal=estimate(),
        power_response=dict(threshold=.5,discharge_tau_s=.02,provenance='Estimated RC energy store and retained crew contact; no flight cartridge calibration'))
    for n in (1,2):s.disposal_config['circuits'][str(n)]['failed']=case=='both_failed' or (case=='backup' and n==1)
    # Separation remains healthy; disposal controller faults occur after release.
    for circuit in s.power.channels.values():circuit['failed']=False
    c.command(dict(command='wire_enable'));s.command(p,1)
    if case in ('backup','both_lost','both_failed'):s.command(p,2)
    rows_all=[];edges=[]
    for n in range(1305):
        if n==1 and case in ('both_lost','restore_primary'):
            for channel in ((1,2) if case=='both_lost' else (1,)):
                s.set_power(p,channel,False);edges.append(dict(seconds=p.seconds,circuit=channel,powered=False))
        if (n==1 and case=='startup_restore') or (n==2 and case=='restore_primary'):
            s.set_power(p,1,True);edges.append(dict(seconds=p.seconds,circuit=1,powered=True))
        start=p.seconds;c.advance(.02,ceil_boundary=True)
        rows=c.command(dict(command='wire_drain'))['frames'];rows_all.extend(rows)
        p=s.propagate(p,rows,c.lib.cpu_cycles(),float(c.hz))
        def pulse(a,k):
            if c.lib.cpu_pulse(a,k):raise ValueError('Separation sensor pulse rejected')
        feedback(p,p.seconds-start,pulse)
    expected=None
    if case=='nominal':expected=.05
    elif case=='both_failed':expected=.03
    elif case=='backup':expected=.03
    elif case=='startup_restore':expected=edges[0]['seconds']+.05
    elif case=='restore_primary':
        loss,restore=(e['seconds'] for e in edges);tau=.05/math.log(2.)
        q=(1-math.exp(-loss/tau))*math.exp(-(restore-loss)/.02)
        expected=restore-tau*math.log(.5/(1-q))
    checks=dict(expected_release=(s.released is not None)==(expected is not None),healthy=p.fault is None and s.fault is None)
    if expected is not None and s.record:
        checks['analytic_release_time']=abs(s.record['seconds']-math.ceil(expected*float(c.hz))/float(c.hz))<1e-10
        checks['analytic_threshold_time']=abs(s.power.channels[str(s.record['command']['circuit'])]['fired_at']-expected)<1e-12
        checks['retained_cm_disconnected']=p.sps is None and s.record['SM_control_disconnected'] is True
        checks['mass_conserved']=abs(p.snapshot()['mass_kg']+s.released.mass+s.disposal.burned-mass)<1e-6
    elif expected is None:
        checks['attached_inventory_retained']=p.sps is not None and abs(p.snapshot()['mass_kg']-mass)<1e-6
    if s.released:
        checks['disposal_burn']=(s.disposal.burned>0)==(case!='both_failed')
        checks['disposal_finished']=not any(s.disposal.rcs.valves) and not any(s.disposal.rcs.electrical)
        checks['continuous_released_clock']=abs(p.seconds-s.released.seconds)<1e-8
        checks['independent_controller']=s.record['independent_SM_disposal_control']
    return dict(passed=all(checks.values()),checks=checks,expected_threshold_s=expected,plant=p.snapshot(),release=s.record,
        released_body=s.released.snapshot() if s.released else None,power=s.power.snapshot(),supply_edges=edges,
        frames=rows_all,cycles=c.lib.cpu_cycles(),historical_separation_validated=False)

def run(runtime,build,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False);results={}
    for case in CASES:
        def acceptance(lm):
            a=execute(Computer('Artemis072'),case);b=execute(CfsLmComputer(lm.bridge,'CM'),case)
            comparisons={key:a[key]==b.get(key) for key in a}
            return dict(passed=a['passed'] and b['passed'] and all(comparisons.values()),comparisons=comparisons,native=a,cfs=b)
        results[case]=isolated(runtime,output/case,acceptance,'sm_disposal',build,prepare=False)
    result=dict(passed=all(r['passed'] for r in results.values()),cases=results,category_c3_complete=False,historical_separation_validated=False)
    (output/'summary.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    return result

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for key in ('runtime','build','output'):parser.add_argument('--'+key,required=True)
    args=parser.parse_args();result=run(args.runtime,args.build,args.output)
    print(json.dumps(dict(passed=result['passed'])));raise SystemExit(not result['passed'])
