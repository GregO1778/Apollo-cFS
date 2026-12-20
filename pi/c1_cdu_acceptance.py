"""Original CM/LM fast-CDU delivery through native and cFS adapters."""
import argparse,json
from pathlib import Path
from original_runtime import OriginalSession
from procedure_schedule import validate

def procedure():
 events=[];checks=[]
 for computer in ('LM','CM'):
  checks.extend(dict(at=2,computer=computer,path=['state','cdu',i],equals=0) for i in range(3))
  for at,count,pulse in ((2,64,0o21),(2.02,65,0o23)):
   events.extend(dict(at=at,computer=computer,action='pulse',address=0o32,value=pulse) for _ in range(count))
  checks.extend(dict(at=at,computer=computer,path=['state','cdu',i],equals=value) for at,values in ((2.02,[64,0,0]),(2.04,[32767,0,0])) for i,value in enumerate(values))
 events.sort(key=lambda x:x['at']);checks.sort(key=lambda x:x['at'])
 p=dict(name='Original LM/CM fast CDU signed-counter acceptance',duration=2.04,events=events,checks=checks)
 validate(p);return p

def native():
 results={}
 for program in ('Luminary210','Artemis072'):
  s=OriginalSession()
  try:
   s.command(dict(command='load',program=program));s.command(dict(command='step',seconds=2))
   initial=s.command(dict(command='state'))['sensors']['cdu']
   s.command(dict(command='sensor',sensor='cdu',axis='x',counts=64,rate='fast'))
   positive=s.command(dict(command='step',seconds=.02))['sensors']['cdu']
   s.command(dict(command='sensor',sensor='cdu',axis='x',counts=-65,rate='fast'))
   negative=s.command(dict(command='step',seconds=.02))['sensors']['cdu']
   results[program]=dict(initial=initial,positive=positive,negative=negative,identity=s.identity())
  finally:s.close()
 return dict(passed=all(r['initial']==[0,0,0] and r['positive']==[64,0,0] and r['negative']==[32767,0,0] for r in results.values()),computers=results,scope='Fast CDU transport and signed counter wrap; not flight dynamics qualification')

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--procedure',action='store_true');a=p.parse_args()
 result=procedure() if a.procedure else native();a.output.write_text(json.dumps(result,indent=2)+'\n')
 print('Procedure exported' if a.procedure else 'PASS' if result['passed'] else 'FAIL')
 raise SystemExit(0 if a.procedure or result['passed'] else 1)
