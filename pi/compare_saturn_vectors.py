"""Independent six-component postflight holdout residuals, with explicit gaps.

This evaluator never supplies states or parameters to the flight simulation.
Passing transport/engine checks is not equivalent to historical agreement.
"""
import argparse
import hashlib
import json
import math
from bisect import bisect_left
from pathlib import Path
from compare_saturn_record import compare,comparison_evidence
from reference_frames import vector

ROOT=Path(__file__).resolve().parent
CATALOG_SHA256='9123b0cd32970608b90ec5daeb580139573e3a3b960e1e33c75f0817fa100532'


def references():
    raw=(ROOT/'references/as512-vector-holdouts.json').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=CATALOG_SHA256:raise ValueError('Vector catalog changed without source review')
    data=json.loads(raw)
    if hashlib.sha256((ROOT/data['source_file']).read_bytes()).hexdigest()!=data['source_sha256']:
        raise ValueError('Postflight vector source identity changed')
    if data['frame']!='PACSS13' or data['reference_point']!='IU' or data['time_basis']!='range_seconds':
        raise ValueError('Unsupported reference coordinates')
    last=-math.inf
    for row in data['records']:
        t=row['range_seconds']
        if type(t) not in (float,int) or not math.isfinite(t) or t<=last:raise ValueError('Ordered reference epochs required')
        last=t
        vector(row['position_m'],3,'Reference position');vector(row['velocity_m_s'],3,'Reference velocity')
    return data


def evaluate(record,*,frame,simulation_zero_range_seconds,reference_used_as_forcing,failed_run_diagnostic=False):
    # Reuse the established original-image/clock/mount/health validation.
    scalar=compare(record,frame=frame,simulation_zero_range_seconds=simulation_zero_range_seconds,reference_used_as_forcing=reference_used_as_forcing,failed_run_diagnostic=failed_run_diagnostic)
    record,healthy=comparison_evidence(record,failed_run_diagnostic)
    source=references();rows=record['trajectory_samples'];times=[r['seconds'] for r in rows]
    results=[];missing=[]
    for ref in source['records']:
        target=ref['range_seconds']-simulation_zero_range_seconds;i=bisect_left(times,target)
        if i==len(times) or i==0 and target!=times[0]:
            missing.append(ref['range_seconds']);continue
        if times[i]==target:point=rows[i];gap=0
        else:
            a,b=rows[i-1:i+1];gap=times[i]-times[i-1]
            if gap>1.01:raise ValueError('Vector checkpoint crosses recording gap')
            f=(target-times[i-1])/gap
            point={k:[x+f*(y-x) for x,y in zip(a[k],b[k])] for k in ('position_m','velocity_m_s')}
        residual={k:[a-b for a,b in zip(point[k],ref[k])] for k in ('position_m','velocity_m_s')}
        results.append(dict(range_seconds=ref['range_seconds'],pdf_page=ref['pdf_page'],interpolation_gap_s=gap,
                            residual=residual,position_error_m=math.hypot(*residual['position_m']),
                            velocity_error_m_s=math.hypot(*residual['velocity_m_s'])))
    return dict(comparisons=results,missing_range_seconds=missing,selected_holdout_coverage_complete=not missing,
                diagnostic_only=failed_run_diagnostic,run_healthy=healthy,run_error=scalar['run_error'],
                scalar_checkpoints=scalar,source_sha256=source['source_sha256'],reference_used_as_forcing=False,
                full_trajectory_validated=False,historical_agreement_passed=None,
                limitations=source['limitations']+['Residuals are reported without inventing an acceptance threshold'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--frame',choices=['PACSS13'],required=True);p.add_argument('--simulation-zero-range',type=float,required=True)
    p.add_argument('--failed-run-diagnostic',action='store_true',help='Report residuals from retained failed-run evidence; never certifies flight')
    p.add_argument('--reference-not-used-as-forcing',action='store_true',required=True);a=p.parse_args()
    result=evaluate(json.loads(a.run.read_text()),frame=a.frame,simulation_zero_range_seconds=a.simulation_zero_range,reference_used_as_forcing=not a.reference_not_used_as_forcing,failed_run_diagnostic=a.failed_run_diagnostic)
    result['run_sha256']=hashlib.sha256(a.run.read_bytes()).hexdigest();a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(comparisons=result['comparisons'],missing=result['missing_range_seconds']),indent=2))
