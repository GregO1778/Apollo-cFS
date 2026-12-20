"""Own and clean up a disposable, unchanged-image cFS powered-flight run."""
import argparse,hashlib,json,shutil,socket,subprocess,tempfile,time
from pathlib import Path
from isolated_cfs import DiagnosticIsolation
from cfs_vehicle import Bridge
from c1_cfs_powered import CfsLmComputer,run

LUMINARY_SHA256='416cb5504424b6941614fd974a8c950c6217ae98ae01331ee0c759ab42561c76'

def verify_flight_image(identity):
    if identity.get('Luminary210.bin')!=LUMINARY_SHA256:
        raise ValueError('Pinned original Luminary 210 flight image required')

def main():
    p=argparse.ArgumentParser();p.add_argument('phase',choices=('ascent','descent'));p.add_argument('--runtime',type=Path,required=True)
    p.add_argument('--build',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Choose a new evidence directory')
    for port in (8052,5013):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:s.bind(('127.0.0.1',port))
    isolation=DiagnosticIsolation();a.output.mkdir(parents=True)
    identity={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (a.runtime/'cf').glob('*.bin')}
    verify_flight_image(identity)
    process=None
    with tempfile.TemporaryDirectory(prefix='apollo-lm-powered-') as temp:
        runtime=Path(temp)/'cpu1';shutil.copytree(a.runtime,runtime)
        modules={}
        for name in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io'):
            source=a.build/'native/default_cpu1/apps'/name/(name+'.so')
            shutil.copy2(source,runtime/'cf'/source.name);modules[name]=hashlib.sha256(source.read_bytes()).hexdigest()
        try:
            with (a.output/'runtime.log').open('w') as log:
                process=isolation.start(runtime,log);deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (a.output/'runtime.log').read_text(errors='replace'):
                    if process.poll() is not None:raise RuntimeError('cFS runtime exited before becoming operational')
                    if time.monotonic()>deadline:raise TimeoutError('cFS startup timeout')
                    time.sleep(.1)
                metadata=dict(flight_image_sha256=identity,module_sha256=modules,isolation=isolation.evidence(process))
                bridge=Bridge()
                try:
                    bridge.wait(lambda:len(bridge.states)==4,timeout=20);computer=CfsLmComputer(bridge)
                    before=computer.cpu_memory(0,0o37)
                    for _ in range(7):computer.cpu_pulse(0o37,0)
                    after=computer.cpu_memory(0,0o37)
                    if before!=0 or after!=7 or computer.cpu_cycles()!=0:raise ValueError('Read-only erasable path differs from physical PIPA counter')
                    rejected=False
                    try:bridge.command('LM','memory_read',0o4000)
                    except ValueError:rejected=True
                    if not rejected or computer.cpu_cycles()!=0:raise ValueError('Out-of-range erasable read was not rejected without execution')
                    metadata['erasable_read_acceptance']=dict(passed=True,initial=before,after_pulses=after,out_of_range_rejected=rejected,cycles=computer.cpu_cycles())
                    for name in bridge.states:bridge.command(name,'pause')
                    bridge.restart_computers()
                finally:bridge.close()
                (a.output/'runtime-identities.json').write_text(json.dumps(metadata,indent=2)+'\n')
                result=run(a.phase,a.output/'powered-flight.json',lambda *args:print(*args,flush=True))
                (a.output/'acceptance.json').write_text(json.dumps(result['acceptance'],indent=2)+'\n')
                print(json.dumps(result['acceptance']),flush=True)
                return 0 if result['acceptance']['passed'] else 1
        finally:
            if process and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=10)
            after={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (a.runtime/'cf').glob('*.bin')}
            if identity!=after:raise RuntimeError('Source flight image changed during cFS acceptance')

if __name__=='__main__':raise SystemExit(main())
