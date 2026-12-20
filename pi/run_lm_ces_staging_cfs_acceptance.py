"""Compare crew ABORT STAGE to automatic CES/EDS release through native and cFS."""
import argparse,hashlib,json,shutil,tempfile,time
from contextlib import ExitStack
from pathlib import Path
from original_fleet import OriginalFleet
from cfs_vehicle import run as vehicle
from cfs_console_service import stop_children
from isolated_cfs import DiagnosticIsolation

CONTACTS=dict(master_arm=False,stage_fire=False,ces_fire=False,abort_stage=False)

def run(runtime,build,output,config=None,expected_release=.07,expected_deadface=False,power_events=None,ces_power=True,expected_fire=None):
    runtime=Path(runtime);build=Path(build);output=Path(output);output.mkdir(exist_ok=False,parents=True)
    if config is None:
        config=json.loads(Path('scenarios/retained-ascent-bench.json').read_text())
        config['descent_engine']['response_s']=0.
        config['staging_sequence']=json.loads(Path('scenarios/lm-timed-staging-bench.json').read_text())['staging_sequence']
        config['ces_sequence']=dict(powered=ces_power,abort_delay_s=.04,provenance='Synthetic CES delay engineering estimate; not flight timing')
    contacts=0o77767
    procedure=dict(name='Crew ABORT STAGE drives CES',duration=.1,
        events=[dict(at=0,computer='LM',action='input',address=0o30,value=contacts)],
        checks=[dict(at=.1,computer='LM',path=['state','channel30'],equals=contacts)])
    from lm_staging import power_schedule
    schedule=power_schedule(power_events,.1)
    f=OriginalFleet()
    try:
        f.command(dict(command='load'));f.command(dict(command='connect_vehicle',configuration=config))
        f.command(dict(command='staging_contacts',**CONTACTS))
        f.command(dict(command='schedule',program='Luminary210',at=0,input=dict(command='input',channel=0o30,value=contacts)))
        for tick in range(5):
            for event in schedule.get(tick,[]):f.command(dict(command='staging_power',channel=event['channel'],powered=event['powered']))
            native=f.command(dict(command='step',seconds=.02))
            if tick==0:before_cut=native
        if native['fault']:raise ValueError(native['fault'])
    finally:f.close()
    (output/'native.json').write_text(json.dumps(native,indent=2)+'\n')
    names=('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')
    paths=[runtime/'cf'/(n+'.so') for n in names]+[build/'native/default_cpu1/apps'/n/(n+'.so') for n in names]
    identities=lambda:{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    before=identities();report=dict(passed=False,full_category_c3_complete=False)
    try:
        with tempfile.TemporaryDirectory(prefix='apollo-timed-staging-') as tmp:
            dest=Path(tmp)/'cpu1';shutil.copytree(runtime,dest)
            for n in names:shutil.copyfile(build/'native/default_cpu1/apps'/n/(n+'.so'),dest/'cf'/(n+'.so'))
            with (output/'core.log').open('w') as log,ExitStack() as cleanup:
                isolation=DiagnosticIsolation();core=isolation.start(dest,log);cleanup.callback(stop_children,[core])
                deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Core startup failed')
                    time.sleep(.1)
                actual=vehicle(.1,config,procedure=procedure,staging_contacts=CONTACTS,staging_power_events=power_events)
                (output/'cfs.json').write_text(json.dumps(actual,indent=2)+'\n')
                if not actual['completed'] or not actual['all_computers_paused']:raise ValueError(actual.get('error','cFS did not finish paused'))
                a=native['vehicle'];b=actual['vehicle'];checks={}
                for field in ('ces_sequence','staging_sequence','stage_events','pipa_pulses','asa_pulses','attached_mass_kg','position_m','velocity_m_s','released_body','radar'):
                    checks[field]=a[field]==b[field]
                if 'flight_services' in config:checks['flight_services']=a['flight_services']==b['flight_services']
                checks['automatic_fire_contact']=a['ces_sequence']['fire_contact']==(ces_power if expected_fire is None else expected_fire)
                first=actual['trace'][0]['vehicle'];early=before_cut['vehicle']
                checks['deadface_before_cut']=all(v['staging_sequence']['deadfaced']==expected_deadface and not v['staging_sequence']['released'] and v['attached_mass_kg']>0 and v['radar']['landing_radar_attached'] and v['radar']['landing_radar_powered']!=expected_deadface for v in (first,early))
                checks['precut_states_equal']=first==early
                if not all(checks.values()):raise ValueError('Native/cFS timed staging differs: '+str(checks))
                release=a['stage_events'][0]['seconds'] if a['stage_events'] else None
                if (release is None)!=(expected_release is None) or release is not None and abs(release-expected_release)>1e-12:raise ValueError('Wrong release outcome or time')
                report.update(passed=True,checks=checks,separation_seconds=release,isolation=isolation.evidence(core),
                              limitation='Automatic CES contact from crew ABORT STAGE; estimated delay and physical shutdown guard, not full CES/EPS/pressurization qualification')
    except Exception as error:report['error']=str(error)
    report['source_sha256']=before;report['sources_unchanged']=before==identities();report['passed'] &= report['sources_unchanged']
    (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('runtime','build','output'):p.add_argument('--'+n,required=True)
    p.add_argument('--unpowered',action='store_true')
    a=p.parse_args();r=run(a.runtime,a.build,a.output,ces_power=not a.unpowered,expected_release=None if a.unpowered else .07);print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
