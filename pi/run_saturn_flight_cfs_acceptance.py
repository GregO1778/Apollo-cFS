"""Coupled Saturn mechanics with original AS-512, native versus isolated cFS.

Synthetic parameters; no claim of flight navigation or historical qualification.
"""
import argparse,copy,hashlib,json,shutil,tempfile,time
from contextlib import ExitStack
from pathlib import Path
from cfs_console_service import stop_children
from cfs_vehicle import Bridge,check_barrier
from isolated_cfs import DiagnosticIsolation
from saturn_sequence_acceptance import write_profile,STAGE_MASK,FIELDS
from saturn_flight_acceptance import native,boundary
from saturn_flight import SaturnFlight
from saturn_flight_fixture import configuration


def run(runtime,build,output,duration=800,vehicle_config=None,batch_steps=False):
    if type(batch_steps) is not bool:raise ValueError('Explicit batch-step selection required')
    runtime=Path(runtime).resolve();build=Path(build).resolve();output=Path(output).resolve()
    output.mkdir(parents=True,exist_ok=False)
    modules={n:build/'native/default_cpu1/apps'/n/(n+'.so') for n in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')}
    watched=[runtime/'cf/AS512-runtime.tsv',*[runtime/'cf'/(n+'.so') for n in modules],*modules.values()]
    def hashes():return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in watched}
    before=hashes();report=dict(batched_steps=batch_steps,passed=False,full_saturn_flight_validated=False,flight_calibration_verified=False)
    try:
        expected=native(duration,vehicle_config)
        (output/'native.json').write_text(json.dumps(expected,indent=2)+'\n')
        with tempfile.TemporaryDirectory(prefix='apollo-saturn-flight-cfs-') as temp:
            destination=Path(temp)/'cpu1';shutil.copytree(runtime,destination)
            profile=write_profile(destination/'cf/AS512-runtime.tsv')
            if profile!=expected['profile']:raise ValueError('Startup profile mismatch')
            for n,p in modules.items():shutil.copyfile(p,destination/'cf'/(n+'.so'))
            with (output/'core.log').open('w') as log,ExitStack() as cleanup:
                isolation=DiagnosticIsolation();core=isolation.start(destination,log);cleanup.callback(stop_children,[core])
                deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('cFS startup failed')
                    time.sleep(.1)
                bridge=Bridge();cleanup.callback(bridge.close);bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
                bridge.command('LVDC','selector_enable',0,STAGE_MASK);bridge.command('LVDC','wire_enable');bridge.command('LVDC','interrupt_enable',0,1)
                plant=SaturnFlight(configuration() if vehicle_config is None else vehicle_config)
                if plant.pad is None:plant.ground_ignite()
                digest=hashlib.sha256();count=0;events=[];feedback=[];samples=[]
                for step in range(round(duration/.02)):
                    if step==900:bridge.command('LVDC','input_bit',(25<<9)|0o57,1)
                    if batch_steps:
                        from cfs_barrier_batch import step_all
                        step_all(bridge,step+1)
                    else:
                        for name in ('LM','CM','AGS','LVDC'):bridge.command(name,'step',step+1,2)
                    check_barrier(bridge.states,step+1)
                    state=bridge.states['LVDC']['state'];cycles=state['cycles'];pending=state['selector']['pending_events']
                    if type(pending) is not int or not 0<=pending<=1024:raise ValueError('Invalid selector queue')
                    rows=[]
                    for _ in range(pending):
                        p=bridge.command('LVDC','selector_pop')
                        if not p['wire_available']:raise ValueError('Missing selector event')
                        rows.append(dict(stage_mask=p['wire_address'],address=p['wire_value']&127,complemented=bool(p['wire_value']&128),cycle=p['wire_cycle'],sequence=p['wire_sequence']))
                    events.extend(rows);frames=[]
                    for _ in range(8192):
                        p=bridge.command('LVDC','wire_pop')
                        if not p['wire_available']:break
                        f=dict(address=p['wire_address'],value=p['wire_value'],cycle=p['wire_cycle'],sequence=p['wire_sequence'])
                        frames.append(f);digest.update(json.dumps(f,sort_keys=True,separators=(',',':')).encode());count+=1
                    else:raise ValueError('Unbounded wire queue')
                    for item in boundary(plant,frames,rows,cycles):
                        if item.get('command')=='input':bridge.command('LVDC','input',item['port'],item['value'])
                        elif item.get('command')=='input_bit':bridge.command('LVDC','input_bit',item['port']|(item['bit']<<9),item['level'])
                        else:bridge.command('LVDC','interrupt_source',item['bit'],item['level'])
                        feedback.append(item)
                    if step%5000==4999:
                        samples.append(dict(seconds=plant.seconds,position_m=plant.position[:],mass_kg=plant.properties['mass'],rate=plant.body.rate[:]))
                        print('cFS integrated',round(plant.seconds),'seconds',flush=True)
                actual=dict(wire_count=count,wire_sha256=digest.hexdigest(),events=events,feedback=feedback,samples=samples,plant=plant.snapshot(),state=copy.deepcopy(bridge.states['LVDC']['state']))
                (output/'cfs.json').write_text(json.dumps(actual,indent=2)+'\n')
                checks={k:actual[k]==expected[k] for k in ('wire_count','wire_sha256','events','feedback','samples','plant')}
                checks['engine_state']=all(actual['state'][k]==expected['state'][k] for k in (*FIELDS,'interrupt_lines'))
                diagnostics=bridge.diagnostics()
                checks['acknowledged']=diagnostics['commands_sent']==diagnostics['commands_confirmed'] and not diagnostics['recent_failures']
                checks['healthy']=all(s['paused'] and not s['fault'] for s in bridge.states.values())
                report.update(passed=all(checks.values()),checks=checks,matched_frames=count,matched_selectors=len(events),diagnostics=diagnostics,isolation=isolation.evidence(core),final_computers=bridge.states)
    except Exception as error:report['error']=str(error)
    finally:
        report['source_identity']=before;report['sources_unchanged']=before==hashes();report['passed'] &= report['sources_unchanged']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('runtime','build','output'):p.add_argument('--'+n,required=True)
    p.add_argument('--seconds',type=float,default=800);p.add_argument('--vehicle-config',type=Path)
    a=p.parse_args();r=run(a.runtime,a.build,a.output,a.seconds,json.loads(a.vehicle_config.read_text()) if a.vehicle_config else None)
    print(json.dumps({k:v for k,v in r.items() if k not in ('source_identity','final_computers')},indent=2));raise SystemExit(not r['passed'])
