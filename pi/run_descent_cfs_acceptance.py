"""Run a fresh, isolated DPS diagnostic on Linux after rebuilding the cFS apps.

Refuses occupied bridge ports. Never stops an existing flight runtime. Starts
and cleans up only its own copied diagnostic process. No flight image is edited.
"""
import argparse,hashlib,json,socket,subprocess,sys,tempfile,time
from pathlib import Path
from descent_acceptance import image_bytes,write_fixtures,compare_cfs
from prepare_propulsion_diagnostic import prepare
from isolated_cfs import DiagnosticIsolation
ROOT=Path(__file__).resolve().parent

def run(runtime,reference,output):
    runtime=Path(runtime).resolve();output=Path(output).resolve()
    saved=json.loads(Path(reference).read_text())
    handover=saved.get('handover',False)
    if type(handover) is not bool:raise ValueError('Boolean handover profile required')
    surface_contact=saved.get('surface_contact',False)
    if type(surface_contact) is not bool or surface_contact and not handover:raise ValueError('Surface-contact profile requires handover')
    variable_mass=saved.get('variable_mass',False)
    if type(variable_mass) is not bool or variable_mass and not handover:raise ValueError('Variable-mass profile requires handover')
    moving_mass=saved.get('moving_mass',False)
    if type(moving_mass) is not bool or moving_mass and (not handover or not variable_mass or surface_contact):raise ValueError('Invalid moving mass profile')
    make_image,make_fixtures=image_bytes,write_fixtures
    if handover:
        from ascent_acceptance import image_bytes as make_image,write_fixtures as make_fixtures
        from functools import partial
        make_fixtures=partial(make_fixtures,surface_contact=surface_contact,variable_mass=variable_mass,moving_mass=moving_mass)
    contact_signal=saved.get('contact_signal',False)
    if type(contact_signal) is not bool or contact_signal and handover:raise ValueError('Invalid contact-signal profile')
    if contact_signal:
        from contact_signal_acceptance import image_bytes as make_image,write_fixtures as make_fixtures
    terrain=saved.get('terrain',False)
    if type(terrain) is not bool or terrain and not contact_signal:raise ValueError('Terrain profile requires contact-signal diagnostic')
    if terrain:
        from terrain_acceptance import image_bytes as make_image,write_fixtures as make_fixtures
    category_d=saved.get('category_d_radar',False)
    if type(category_d) is not bool or category_d and (not contact_signal or terrain):raise ValueError('Invalid Category D radar diagnostic')
    if category_d:
        from category_d_acceptance import image_bytes as make_image,write_fixtures as make_fixtures
    radar_control=saved.get('radar_control',False)
    if type(radar_control) is not bool or radar_control and (category_d or contact_signal or handover or terrain):raise ValueError('Invalid radar control profile')
    if radar_control:
        from radar_control_acceptance import image_bytes as make_image,write_fixtures as make_fixtures
    if not saved.get('passed') or saved.get('count') not in (-128,128):raise ValueError('Passing signed DPS native reference required')
    gimbal=saved.get('gimbal',False)
    separation=saved.get('separation',False)
    if type(separation) is not bool or separation and gimbal:raise ValueError('Unsupported separation profile')
    if type(gimbal) is not bool:raise ValueError('Boolean gimbal profile required')
    if handover and (not separation or gimbal or saved.get('separate_at')!=.2):raise ValueError('Invalid handover reference profile')
    if saved.get('diagnostic_image_sha256')!=hashlib.sha256(make_image(saved['count'],gimbal)).hexdigest():raise ValueError('Reference diagnostic image differs')
    if output.exists():raise ValueError('Choose a new evidence directory')
    # Check before creating a run or altering any process. A controller already
    # owning telemetry is as much a conflict as an existing cFS bridge.
    for port in (8052,5013):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:s.bind(('127.0.0.1',port))
    isolation=DiagnosticIsolation()
    output.mkdir(parents=True);make_fixtures(output,saved['count'],gimbal,separation)
    process=None
    with tempfile.TemporaryDirectory(prefix='apollo-dps-') as d:
        destination=Path(d)/'cpu1'
        metadata=prepare(runtime,destination,diagnostic_image=make_image(saved['count'],gimbal),profile='SYNTHETIC PROPULSION DIAGNOSTIC — NOT LUMINARY FLIGHT SOFTWARE')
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
                command=[sys.executable,str(ROOT/'cfs_vehicle.py'),'--seconds','1','--configuration',str(output/'descent-diagnostic.json'),'--procedure',str(output/'descent-diagnostic-procedure.json'),'--output',str(output/'cfs-vehicle.json')]
                if separation:command+=['--separate-at','.2' if handover else '.5']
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
