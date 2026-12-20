"""Read-only independent checkpoint residuals from a completed native flight record.

This diagnoses the two published orbit checkpoints. It neither drives nor fits
vehicle parameters, and cannot substitute for full-trajectory qualification.
"""
import argparse,hashlib,json,math
from bisect import bisect_left
from pathlib import Path
from as512_postflight import references
from saturn_mission_reference import frames,mission,clock
from reference_frames import vector


def comparison_evidence(record,failed_run_diagnostic=False):
    if type(failed_run_diagnostic) is not bool:raise ValueError('Explicit diagnostic mode required')
    evidence=record.get('validation_context') if failed_run_diagnostic and record.get('passed') is not True else record
    if not isinstance(evidence,dict):raise ValueError('Flight evidence missing')
    healthy=(record.get('passed') is True and not record.get('error') and
             evidence.get('state',{}).get('failure')==0 and
             not evidence.get('state',{}).get('as512_navigation',{}).get('mode_code24',8192)&8192 and
             evidence.get('navigation',{}).get('fault') is None)
    if not healthy and not failed_run_diagnostic:raise ValueError('Healthy original-engine completion evidence required')
    return evidence,healthy


def compare(record,*,frame,simulation_zero_range_seconds,reference_used_as_forcing,failed_run_diagnostic=False):
    if frame!='PACSS13':raise ValueError('Explicit PACSS13 run declaration required')
    if reference_used_as_forcing is not False:raise ValueError('Reference-forced runs cannot be independent comparisons')
    if type(simulation_zero_range_seconds) not in (int,float) or not math.isfinite(simulation_zero_range_seconds) or simulation_zero_range_seconds!=mission()['grr_range_seconds']:raise ValueError('Mission GRR clock mapping required')
    original_record=record
    record,healthy=comparison_evidence(record,failed_run_diagnostic)
    profile=record.get('profile',{})
    if profile.get('preflight_gmt_seconds')!=clock()['preflight_gmt_seconds'] or profile.get('archived_words')!=profile.get('preserved_archived_words') or not profile.get('archived_words'):raise ValueError('Preserved mission-clock original image required')
    nav=record['navigation_configuration'];rows=record.get('trajectory_samples',[])
    if len(rows)<2:raise ValueError('Recorded IU trajectory required')
    times=[]
    for row in rows:
        t=row['seconds']
        if type(t) not in (int,float) or not math.isfinite(t) or times and t<=times[-1]:raise ValueError('Strictly monotone finite trajectory required')
        if row.get('component')!=nav['component'] or row.get('offset_from_component_m')!=nav['offset_m']:raise ValueError('Recorded sensor mount differs from navigation mount')
        vector(row['position_m'],3,'Recorded position');vector(row['velocity_m_s'],3,'Recorded velocity');times.append(t)
    source=references();transform=frames();results=[];missing=[]
    for reference in source['states']:
        t=float(reference['range_seconds']);target=t-simulation_zero_range_seconds;i=bisect_left(times,target)
        if i==len(times) or i==0 and target!=times[0]:missing.append(reference['event']);continue
        if times[i]==target:point=rows[i];gap=0.
        else:
            a,b=rows[i-1],rows[i];gap=times[i]-times[i-1]
            if gap>1.01:raise ValueError('Checkpoint crosses a trajectory recording gap')
            f=(target-times[i-1])/gap;point={k:[x+f*(y-x) for x,y in zip(a[k],b[k])] for k in ('position_m','velocity_m_s')}
        actual=transform.geodetic_state(t,point['position_m'],point['velocity_m_s'])
        results.append(dict(event=reference['event'],range_seconds=t,interpolation_gap_s=gap,
            actual={k:actual[k] for k in ('altitude_m','speed_m_s')},reference={k:float(reference[k]) for k in ('altitude_m','speed_m_s')},
            residual={k:actual[k]-float(reference[k]) for k in ('altitude_m','speed_m_s')},source_pdf_page=reference['pdf_page']))
    return dict(checkpoint_coverage_complete=not missing,missing=missing,comparisons=results,reference_source_sha256=source['source_sha256'],
        diagnostic_only=failed_run_diagnostic,run_healthy=healthy,run_error=original_record.get('error'),
        original_image_sha256=profile['image_sha256'],model_source_sha256=record.get('model_source_sha256',{}),reference_used_as_forcing=False,
        full_trajectory_validated=False,flight_calibration_verified=False,
        limitations=['Two scalar orbit checkpoints, not a six-component full trajectory','No acceptance budget inferred from agreement or source reconstruction uncertainty','Independent evaluator reads the finished record; metadata alone does not prove independence of model fitting'])

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--frame',required=True,choices=['PACSS13']);p.add_argument('--simulation-zero-range',type=float,required=True);p.add_argument('--reference-not-used-as-forcing',action='store_true',required=True);a=p.parse_args()
    report=compare(json.loads(a.run.read_text()),frame=a.frame,simulation_zero_range_seconds=a.simulation_zero_range,reference_used_as_forcing=not a.reference_not_used_as_forcing)
    report['run_sha256']=hashlib.sha256(a.run.read_bytes()).hexdigest();a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:report[k] for k in ('checkpoint_coverage_complete','missing','comparisons')},indent=2))
