"""Original FP8 automatic orbital cutoff with failed PGNS or healthy handback; native/cFS replay."""
import argparse,json
from pathlib import Path
from ags_qualified_initialization import Session
from ags_powered_abort import execute
from run_lm_reference_clock_cfs_acceptance import run

def flight(bridge=None,*,healthy_return=False):
 # Roll the initial optical alignment so the orbital maneuver stays
 # away from the middle-gimbal singularity. P51 computes the real matrix.
 s=Session(bridge);initial=s.initialize(body_to_inertial=[2**-.5,2**-.5,0,0] if healthy_return else None)
 if not initial['passed']:return dict(passed=False,initialization=initial)
 result=execute(s,initial,duration=600,orbital=True,healthy_return=healthy_return,return_pgns=healthy_return)
 return dict(passed=result['passed'],initialization=initial,flight=result)
def main(runtime,build,output,*,healthy_return=False):
 out=Path(output);out.mkdir(parents=True,exist_ok=False)
 native=flight(healthy_return=healthy_return);(out/'native.json').write_text(json.dumps(native,indent=2)+'\n')
 checks=dict(native=native['passed']);actual=None
 if native['passed']:
  actual=run(runtime,out/'cfs',initializer=lambda c:flight(c.bridge,healthy_return=healthy_return),result_name='orbital_abort',build=build,prepare=False)
  checks['cfs']=actual['passed']
  if actual['passed']:
   checks['all_flight_samples']=native['flight']==actual['orbital_abort']['flight']
   checks['navigation']=native['initialization']['navigation']==actual['orbital_abort']['initialization']['navigation']
   checks['alignment']=native['initialization']['matrix']==actual['orbital_abort']['initialization']['matrix']
 report=dict(passed=all(checks.values()) and checks.get('cfs',False),checks=checks,orbital_acceptance=native.get('flight',{}).get('orbital_acceptance'),historical_trajectory_validated=False)
 (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n');return report
if __name__=='__main__':
 p=argparse.ArgumentParser()
 for n in ('runtime','build','output'):p.add_argument('--'+n,required=True)
 p.add_argument('--healthy-return',action='store_true')
 a=p.parse_args();r=main(a.runtime,a.build,a.output,healthy_return=a.healthy_return);print(json.dumps(r),flush=True);raise SystemExit(not r['passed'])
