"""Synthetic one-second native/cFS rigid-stage parity check, not a flight validation."""
import argparse,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parent

def compare(a,b,path='vehicle'):
 if isinstance(a,dict):
  if not isinstance(b,dict) or set(a)!=set(b):raise ValueError(path+': field mismatch')
  for k in a:compare(a[k],b[k],path+'.'+k)
 elif isinstance(a,list):
  if not isinstance(b,list) or len(a)!=len(b):raise ValueError(path+': length mismatch')
  for i,(x,y) in enumerate(zip(a,b)):compare(x,y,f'{path}[{i}]')
 elif type(a) in (float,int) and type(b) in (float,int):
  if not math.isclose(a,b,rel_tol=1e-11,abs_tol=1e-9):raise ValueError(path+': numeric mismatch')
 elif a!=b:raise ValueError(path+': value mismatch')

def run(cfs_path=None,configuration=None):
 from original_fleet import OriginalFleet
 config=json.loads((configuration or ROOT/'scenarios/rigid-stage-bench.json').read_text())
 fleet=OriginalFleet()
 try:
  fleet.command(dict(command='load'));fleet.command(dict(command='connect_vehicle',configuration=config))
  fleet.command(dict(command='schedule_stage',at=.4));s=fleet.command(dict(command='step',seconds=1))
  if s.get('fault'):raise ValueError(s['fault'])
  report=dict(passed=True,historical_mission_validated=False,flight_calibration_verified=False,vehicle=s['vehicle'],cycles={n:v['cycles'] for n,v in s['computers'].items()},duration_seconds=1)
  if cfs_path:
   cfs=json.loads(Path(cfs_path).read_text())
   if not cfs['completed'] or not cfs['all_computers_paused']:raise ValueError('cFS run incomplete or pause unconfirmed')
   compare(report['vehicle'],cfs['vehicle'])
   for n,p in dict(LM='Luminary210',CM='Artemis072',AGS='FP8',LVDC='AS512').items():
    if cfs['computers'][n]['cycles']!=report['cycles'][p]:raise ValueError(n+': cycle mismatch')
   report.update(cfs_vehicle_match=True,cfs_all_computers_paused=True,cfs_evidence=str(cfs_path))
  return report
 finally:fleet.close()

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--compare',type=Path);p.add_argument('--configuration',type=Path);p.add_argument('--reference',type=Path,help='Compare saved native evidence without native runtime dependencies');p.add_argument('--output',type=Path,default=Path('validation/native-rigid-stage.json'));a=p.parse_args()
 if a.reference:
  if not a.compare:p.error('--reference requires --compare')
  report=json.loads(a.reference.read_text());cfs=json.loads(a.compare.read_text())
  if not report.get('passed') or not cfs.get('completed') or not cfs.get('all_computers_paused'):raise ValueError('Passing native and completed paused cFS evidence required')
  compare(report['vehicle'],cfs['vehicle'])
  for n,p in dict(LM='Luminary210',CM='Artemis072',AGS='FP8',LVDC='AS512').items():
   if cfs['computers'][n]['cycles']!=report['cycles'][p]:raise ValueError(n+': cycle mismatch')
  report.update(cfs_vehicle_match=True,cfs_all_computers_paused=True,cfs_evidence=str(a.compare),reference_evidence=str(a.reference))
 else:report=run(a.compare,a.configuration)
 a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2)+'\n');print('Rigid-stage check passed')
