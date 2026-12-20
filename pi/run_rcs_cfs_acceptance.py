"""Run a fresh, isolated RCS diagnostic on Linux after rebuilding the cFS apps.

Refuses occupied bridge ports. Never stops an existing flight runtime. Starts
and cleans up only its own copied diagnostic process. No flight image is edited.
"""
import argparse,hashlib,json,socket,subprocess,sys,tempfile,time
from pathlib import Path
from rcs_crew_acceptance import image_bytes,write_fixtures,compare_cfs
from prepare_propulsion_diagnostic import prepare
from isolated_cfs import DiagnosticIsolation
ROOT=Path(__file__).resolve().parent

def run(runtime,reference,output):
    runtime=Path(runtime).resolve();output=Path(output).resolve()
    saved=json.loads(Path(reference).read_text())
    if not saved.get('passed') or saved.get('profile')!='synthetic RCS crew isolation in original AGC engine':raise ValueError('Passing RCS native reference required')
    if saved.get('diagnostic_image_sha256')!=hashlib.sha256(image_bytes()).hexdigest():raise ValueError('Reference diagnostic image differs')
    if output.exists():raise ValueError('Choose a new evidence directory')
    # Check before creating a run or altering any process. A controller already
    # owning telemetry is as much a conflict as an existing cFS bridge.
    for port in (8052,5013):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:s.bind(('127.0.0.1',port))
    isolation=DiagnosticIsolation()
    output.mkdir(parents=True);write_fixtures(output)
    process=None
    with tempfile.TemporaryDirectory(prefix='apollo-rcs-') as d:
        destination=Path(d)/'cpu1'
        metadata=prepare(runtime,destination,diagnostic_image=image_bytes(),profile='SYNTHETIC PROPULSION DIAGNOSTIC — NOT LUMINARY FLIGHT SOFTWARE')
        metadata['native_reference_sha256']=hashlib.sha256(Path(reference).read_bytes()).hexdigest()
        metadata['runtime_sha256']={p.relative_to(runtime).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in runtime.rglob('*') if p.is_file() and (p.name=='core-cpu1' or p.name.startswith('orig_') and p.suffix=='.so')}
        (output/'runtime-identities.json').write_text(json.dumps(metadata,indent=2)+'\n',encoding='utf-8')
        try:
            with (output/'runtime.log').open('w') as log:
                process=isolation.start(destination,log)
                deadline=time.monotonic()+20
                while 'OPERATIONAL' not in (output/'runtime.log').read_text(errors='replace'):
                    if process.poll() is not None:raise RuntimeError('Diagnostic core exited; inspect runtime.log')
                    if time.monotonic()>deadline:raise TimeoutError('Diagnostic core did not become operational')
                    time.sleep(.1)
                metadata['isolation']=isolation.evidence(process)
                (output/'runtime-identities.json').write_text(json.dumps(metadata,indent=2)+'\n',encoding='utf-8')
                command=[sys.executable,str(ROOT/'cfs_vehicle.py'),'--seconds','1','--configuration',str(output/'rcs-diagnostic.json'),'--procedure',str(output/'rcs-diagnostic-procedure.json'),'--output',str(output/'cfs-vehicle.json')]
                subprocess.run(command,cwd=ROOT,check=True,timeout=90)
            result=compare_cfs(saved,json.loads((output/'cfs-vehicle.json').read_text()))
            result['evidence']='cfs-vehicle.json';result['runtime_identities']='runtime-identities.json'
            (output/'parity.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
            return result
        finally:
            if process and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=10)
            if hashlib.sha256((runtime/'cf/Luminary210.bin').read_bytes()).hexdigest()!=metadata['original_luminary_sha256']:
                raise RuntimeError('Source flight image changed during diagnostic')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True,type=Path);p.add_argument('--reference',required=True,type=Path);p.add_argument('--output-dir',required=True,type=Path);a=p.parse_args()
    print(json.dumps(run(a.runtime,a.reference,a.output_dir),indent=2))
