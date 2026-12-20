"""Original-controller dock, release and 200 m withdrawal, with cFS parity."""
import json
from pathlib import Path
from cm_lm_controlled_docking_acceptance import run
from run_lm_reference_clock_cfs_acceptance import run as isolated
from c1_cfs_powered import CfsLmComputer

def compare(native,actual):
 from evidence_encoding import value
 native,actual=value(native),value(actual)
 checks={k:native[k]==actual[k] for k in ('checks','samples','cm','lm','joint')}
 for name in ('navigation','output_sha256','boundaries','cm_cycles','lm_cycles'):checks['link.'+name]=native['link'][name]==actual['link'][name]
 a,b=native['departure'],actual['departure']
 for key in ('passed','checks','joint','rows','error','historical_validation','limitation'):checks['departure.'+key]=a[key]==b[key]
 for phase in ('before','after'):
  for key in ('cm','lm'):checks[phase+'.'+key]=a[phase][key]==b[phase][key]
  for key in ('navigation','output_sha256','boundaries','cm_cycles','lm_cycles'):checks[phase+'.link.'+key]=a[phase]['link'][key]==b[phase]['link'][key]
 checks['cfs_ags_feedback']=actual['link']['ags_control_sample']['source']=='cfs'
 return checks

def main(runtime,build,output):
 out=Path(output);out.mkdir(exist_ok=False)
 native=run(departure=True);(out/'native.json').write_text(json.dumps(native,indent=2));print('native',native['passed'],flush=True)
 if not native['passed']:raise ValueError('Native dock-to-departure gate failed')
 def execute(lm):return run(CfsLmComputer(lm.bridge,'CM'),lm,departure=True)
 actual=isolated(runtime,out/'cfs',initializer=execute,result_name='departure',build=build,prepare=False)
 checks=dict(cfs_run=actual['passed'])
 if actual['passed']:checks.update(compare(native,actual['departure']))
 report=dict(passed=all(checks.values()),checks=checks,error=actual.get('error'),historical_trajectory_validated=False,actual_powered_ascent_prefix=False)
 (out/'summary.json').write_text(json.dumps(report,indent=2));return report
