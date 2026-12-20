"""Real FP8 attitude outputs and ASA feedback across CES staging and authority transfer.

This is an unaligned hardware-interface exercise, not a navigation-qualified abort.
"""
import argparse,json,hashlib,shutil,tempfile,time
from contextlib import ExitStack
from isolated_cfs import DiagnosticIsolation
from cfs_console_service import stop_children
from pathlib import Path
from original_fleet import OriginalFleet
from cfs_vehicle import run as vehicle
from run_lm_reference_clock_cfs_acceptance import run as isolated
from lm_flight_services import estimate as services
from ags_atca import estimate as atca
from lm_control_data import rcs_configuration

def execute(lm,case):
    config=json.loads(Path('scenarios/retained-ascent-bench.json').read_text())
    config['descent_engine']['response_s']=0.
    config['staging_sequence']=json.loads(Path('scenarios/lm-timed-staging-bench.json').read_text())['staging_sequence']
    config['ces_sequence']=dict(powered=True,abort_delay_s=.04,provenance='Estimated bench delay')
    config['flight_services']=services();config['ags_atca']=atca();config['ags_atca']['failed']=case=='failed-atca'
    config['rcs']=rcs_configuration([6.3,0,0]);config['asa_gyro_calibration']={}
    def diag(x):return [[x if i==j else 0. for j in range(3)] for i in range(3)]
    retained=8000+config['fuel_kg']+config['rcs']['fuel_kg']
    config['attached_stage']['rigid_separation']=dict(retained_inertia_kg_m2=diag(retained),released_inertia_kg_m2=diag(1000),com_separation_body_m=[0,0,0],application_point_body_m=[0,0,0],provenance='Coincident centers, documented interface bench estimate')
    config['rigid_body']=dict(inertia_kg_m2=diag(retained+1000),external_body_torque_nm=[0,0,0],thrust_lever_body_m=[0,0,0],provenance='Estimated component inertia')
    config['mass_properties']=dict(retained_dry_inertia_kg_m2=diag(8000),main_fuel_inertia_per_kg_m2=diag(1),rcs_fuel_inertia_per_kg_m2=diag(1),stage_dry_inertia_kg_m2=diag(1000),stage_fuel_inertia_per_kg_m2=diag(1),provenance='Estimated distributed mass depletion')
    events=[dict(at=0,computer='LM',action='input',address=0o30,value=0o76777),
            dict(at=1,computer='LM',action='input',address=0o30,value=0o77767),
            dict(at=2,computer='LM',action='input',address=0o30,value=0o76767)]
    procedure=dict(name='PGNS to original FP8, abort staging, then PGNS ownership',duration=3,events=events,
                   checks=[dict(at=3,computer='LM',path=['state','channel30'],equals=0o76767)])
    f=OriginalFleet();native_trace=[]
    try:
        f.command(dict(command='load'));f.command(dict(command='connect_vehicle',configuration=config))
        for e in events:f.command(dict(command='schedule',program='Luminary210',at=e['at'],input=dict(command='input',channel=e['address'],value=e['value'])))
        for i in range(150):
            result=f.command(dict(command='step',seconds=.02))
            if result['fault']:raise ValueError(result['fault'])
            native_trace.append(result['vehicle'])
    finally:f.close()
    actual=vehicle(3,config,procedure=procedure)
    checks=dict(completed=actual['completed'],paused=actual['all_computers_paused'])
    if actual['completed']:
        n=native_trace[-1];v=actual['vehicle']
        checks.update(final_state=n==v,all_samples=len(native_trace)==len(actual['trace'])==150 and all(a==b['vehicle'] for a,b in zip(native_trace,actual['trace'])),
            released=len(v['stage_events'])==1,transfer=v['flight_services']['descent_disconnected'],
            release_time=abs(v['stage_events'][0]['seconds']-1.07)<1e-9,
            ags_fired=(v['rcs']['fuel_kg']<config['rcs']['fuel_kg'])==(case!='failed-atca'),
            returned_to_pgns=v['ags_atca']['jet_words']==[0,0],
            original_ags_ports=result['computers']['FP8']['ports']==actual['computers']['AGS']['state']['ports'],
            original_ags_discrete_inputs=result['computers']['FP8']['input_ports'][4]==actual['computers']['AGS']['state']['discrete_inputs'],
            abort_contact=not bool(actual['computers']['AGS']['state']['discrete_inputs']&0o1000),
            followup_contact=not bool(actual['computers']['AGS']['state']['discrete_inputs']&0o40000))
    return dict(passed=all(checks.values()),checks=checks,native=native_trace,actual=actual,flight_alignment_validated=False)

def main(runtime,build,output):
    root=Path(output);root.mkdir(parents=True,exist_ok=False);results={}
    for case in ('nominal','failed-atca'):
        out=root/case;out.mkdir()
        paths=[Path(runtime)/'cf'/(n+'.so') for n in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')]
        paths += [Path(build)/'native/default_cpu1/apps'/n/(n+'.so') for n in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')]
        identity=lambda:{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
        before=identity();r=dict(passed=False)
        try:
            with tempfile.TemporaryDirectory(prefix='apollo-ags-atca-') as tmp:
                dest=Path(tmp)/'cpu1';shutil.copytree(runtime,dest)
                for source in paths[5:]:shutil.copyfile(source,dest/'cf'/source.name)
                with (out/'core.log').open('w') as log,ExitStack() as cleanup:
                    isolation=DiagnosticIsolation();core=isolation.start(dest,log);cleanup.callback(stop_children,[core])
                    deadline=time.monotonic()+30
                    while 'OPERATIONAL' not in (out/'core.log').read_text(errors='replace'):
                        if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Core startup failed')
                        time.sleep(.1)
                    r=execute(None,case);r['isolation']=isolation.evidence(core)
        except Exception as error:r['error']=str(error)
        r['source_sha256']=before;r['sources_unchanged']=before==identity();r['passed'] &= r['sources_unchanged']
        (out/'summary.json').write_text(json.dumps(r,indent=2)+'\n');results[case]=r
    r=dict(passed=all(v['passed'] for v in results.values()),cases=results)
    (root/'summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'])));raise SystemExit(not r['passed'])
