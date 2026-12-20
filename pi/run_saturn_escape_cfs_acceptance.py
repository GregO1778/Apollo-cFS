"""Actual EDS-to-escape physical sequence with original AS512 native/cFS parity."""
import json
from pathlib import Path
from saturn_escape_fixture import configuration
from run_saturn_flight_cfs_acceptance import run

def main(runtime,build,output):
 out=Path(output);out.mkdir(exist_ok=False);cases={}
 for name in ('nominal','overrate','primary-unpowered','both-unpowered','motor-failed'):
  c=configuration()
  if name!='nominal':c['body_rate_rad_s']=[.5,0.,0.]
  if name in ('primary-unpowered','both-unpowered'):c['escape']['circuits']['1']['powered']=False
  if name=='both-unpowered':c['escape']['circuits']['2']['powered']=False
  if name=='motor-failed':c['escape']['motor_failed']=True
  result=run(runtime,build,out/name,1.,c,batch_steps=True);checks={'native_cfs_parity':result['passed']}
  if result['passed']:
   plant=json.loads((out/name/'cfs.json').read_text())['plant'];e=plant['escape'];released=name not in ('nominal','both-unpowered');burned=released and name!='motor-failed'
   checks.update(eds_requested=e['requested']==(name!='nominal'),physical_release=e['released']==released,finite_motor=abs(e['burned_kg']-(1. if burned else 0.))<1e-9,inventory_conserved=abs(e['fuel_kg']+e['burned_kg']-1.)<1e-9,escape_body=any(x['name']=='CM_ESCAPE' for x in plant['released_bodies'])==released,distributor_connected=plant['eds_rates']['escape_sequencer_connected'])
  cases[name]=dict(passed=all(checks.values()),checks=checks,error=result.get('error'));print(name,json.dumps(cases[name]),flush=True)
 report=dict(passed=all(x['passed'] for x in cases.values()),cases=cases,historical_escape_validated=False,scope='Original AS512 running with physical rate voting, redundant firing power, actual rigid CM/tower release and finite axial escape impulse; small estimated bench, not complete crew recovery')
 (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n');return report
