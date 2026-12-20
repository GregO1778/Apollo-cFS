"""Run original CM/LM fast-CDU checks in a disposable Linux cFS runtime."""
import argparse,hashlib,json,shutil,time
from pathlib import Path
from c1_cdu_acceptance import procedure
from cfs_procedure import run
from isolated_cfs import DiagnosticIsolation

def execute(runtime,output,build=None):
 runtime=Path(runtime).resolve();output=Path(output).resolve()
 if output.exists() or runtime==output or runtime in output.parents:raise ValueError('New evidence directory outside source runtime required')
 if not (runtime/'core-cpu1').is_file():raise ValueError('Installed cpu1 runtime required')
 isolation=DiagnosticIsolation();output.mkdir(parents=True)
 destination=output/'runtime';shutil.copytree(runtime,destination)
 hashes={}
 for name in ('Luminary210.bin','Artemis072.bin'):
  source=(runtime/'cf'/name).read_bytes();copied=(destination/'cf'/name).read_bytes()
  if source!=copied:raise ValueError('Flight image copy differs')
  hashes[name]=hashlib.sha256(source).hexdigest()
 modules={}
 if build:
  for name in ('orig_lm','orig_cm','orig_ags','orig_lvdc'):
   candidates=list(Path(build).resolve().rglob(name+'.so'))
   if len(candidates)!=1:raise ValueError('Exactly one rebuilt module required: '+name)
   shutil.copy2(candidates[0],destination/'cf'/(name+'.so'))
   modules[name]=hashlib.sha256(candidates[0].read_bytes()).hexdigest()
 p=procedure();(output/'procedure.json').write_text(json.dumps(p,indent=2)+'\n')
 process=None;report={}
 try:
  with (output/'runtime.log').open('w') as log:
   process=isolation.start(destination,log);time.sleep(.5)
   evidence=isolation.evidence(process)
   report=run(p);report.update(isolation=evidence,flight_images=hashes,rebuilt_modules=modules)
 finally:
  if process is not None and process.poll() is None:
   process.terminate()
   try:process.wait(timeout=5)
   except Exception:
    process.kill();process.wait(timeout=5)
  (output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
 return report

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);p.add_argument('--build');a=p.parse_args()
 r=execute(a.runtime,a.output,a.build);print('PASS' if r.get('passed') else json.dumps(r));raise SystemExit(0 if r.get('passed') else 1)
