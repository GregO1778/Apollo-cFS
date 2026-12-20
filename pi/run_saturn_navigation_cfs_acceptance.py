"""Live original cFS Saturn mechanics/navigation feedback, versus native.

Run in a private network namespace with loopback enabled. This is a synthetic
normal-flight interface bench, not historical launch qualification.
"""
import argparse,hashlib,json,shutil,tempfile,time
from contextlib import ExitStack
from pathlib import Path
from cfs_console_service import stop_children
from cfs_vehicle import Bridge,check_barrier
from isolated_cfs import DiagnosticIsolation
from lvdc_flight_startup import write_flight_profile
from saturn_sequence_acceptance import STAGE_MASK,FIELDS
import saturn_navigation_acceptance as acceptance


def record_count(records):
    return records['record_count'] if isinstance(records,dict) else len(records)


def run(runtime,build,output,steps=1500,vehicle_config=None,navigation_config=None,preflight_gmt_seconds=20000.,expected_halt=False,expected_resolver_rejection=False,compact_records=False,suppress_unchanged_inputs=False,batch_steps=False):
    if type(batch_steps) is not bool:raise ValueError('Explicit batch-step selection required')
    if expected_halt and expected_resolver_rejection:raise ValueError('Choose only one negative diagnostic')
    negative=expected_halt or expected_resolver_rejection
    runtime=Path(runtime).resolve();build=Path(build).resolve();output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    modules={n:build/'native/default_cpu1/apps'/n/(n+'.so') for n in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')}
    model_before=acceptance.model_source_identity()
    watched=[runtime/'cf/AS512-runtime.tsv',*[runtime/'cf'/(n+'.so') for n in modules],*modules.values(),
             *[Path(acceptance.__file__).resolve().parent/name for name in model_before]]
    def hashes():return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in watched}
    before=hashes();report=dict(batched_steps=batch_steps,passed=False,full_saturn_flight_validated=False,flight_calibration_verified=False,
                              expected_outcome='LE50 failure with zeroed commands' if expected_halt else 'yaw-backup resolver mode rejection' if expected_resolver_rejection else 'healthy short interface run')
    bridge=None
    try:
        expected=acceptance.native(steps,vehicle_config,navigation_config,preflight_gmt_seconds,expected_halt,expected_resolver_rejection,compact_records=compact_records,suppress_unchanged_inputs=suppress_unchanged_inputs,progress=lambda r:print("native",r["seconds"],flush=True));(output/'native.json').write_text(json.dumps(expected,indent=2)+'\n')
        profile=write_flight_profile(output/'normal.tsv',preflight_gmt_seconds,acceptance.preflight_roll(vehicle_config,navigation_config))
        if profile!=expected['profile']:raise ValueError('Native/cFS startup profiles differ')
        with tempfile.TemporaryDirectory(prefix='saturn-nav-cfs-') as temp:
            destination=Path(temp)/'cpu1';shutil.copytree(runtime,destination);shutil.copyfile(output/'normal.tsv',destination/'cf/AS512-runtime.tsv')
            for n,p in modules.items():shutil.copyfile(p,destination/'cf'/(n+'.so'))
            with (output/'core.log').open('w') as log,ExitStack() as cleanup:
                isolation=DiagnosticIsolation();core=isolation.start(destination,log);cleanup.callback(stop_children,[core])
                deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('cFS startup failed')
                    time.sleep(.1)
                bridge=Bridge();cleanup.callback(bridge.close);bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
                bridge.command('LVDC','selector_enable',0,STAGE_MASK);bridge.command('LVDC','wire_enable');bridge.command('LVDC','interrupt_enable',0,1)
                if navigation_config and navigation_config.get('request_driven_resolvers'):bridge.command('LVDC','resolver_enable',0,2)
                def state():return bridge.states['LVDC']['state']
                def advance(sequence):
                    if batch_steps:
                        from cfs_barrier_batch import step_all
                        step_all(bridge,sequence)
                    else:
                        for name in ('LM','CM','AGS','LVDC'):bridge.command(name,'step',sequence,2)
                    check_barrier(bridge.states,sequence)
                def drain():
                    rows=[];frames=[];pending=state()['selector']['pending_events']
                    if type(pending) is not int or not 0<=pending<=1024:raise ValueError('Invalid selector queue')
                    for _ in range(pending):
                        p=bridge.command('LVDC','selector_pop')
                        if not p['wire_available']:raise ValueError('Missing selector event')
                        rows.append(dict(stage_mask=p['wire_address'],address=p['wire_value']&127,complemented=bool(p['wire_value']&128),cycle=p['wire_cycle'],sequence=p['wire_sequence']))
                    for _ in range(8192):
                        p=bridge.command('LVDC','wire_pop')
                        if not p['wire_available']:return frames,rows
                        frames.append(dict(address=p['wire_address'],value=p['wire_value'],cycle=p['wire_cycle'],sequence=p['wire_sequence']))
                    raise ValueError('Unbounded wire queue')
                actual=acceptance.exercise(lambda p,v:bridge.command('LVDC','input',p,v),
                    lambda p,b,v:bridge.command('LVDC','input_bit',p|(b<<9),v),
                    lambda b,v:bridge.command('LVDC','interrupt_source',b,v),advance,drain,state,
                    lambda a:state()['as512_navigation']['resolver_operands'][(0o300,0o340).index(a)],steps,vehicle_config,navigation_config,expected_halt=expected_halt,expected_resolver_rejection=expected_resolver_rejection,compact_records=compact_records,suppress_unchanged_inputs=suppress_unchanged_inputs,progress=lambda r:print("cFS",r["seconds"],flush=True),resolver_sample=lambda bank,value:bridge.command('LVDC','resolver_sample',bank,value))
                actual['profile']=profile
                actual['model_source_sha256']=expected.get('model_source_sha256',{})
                actual['model_source_identity_basis']='Same frozen model source used for native and cFS propagation in this process'
                (output/'cfs.json').write_text(json.dumps(actual,indent=2)+'\n')
                fields=('step','cycles','liftoff_input','last_frames','last_samples','plant','navigation','negative_test_passed','error','trajectory_samples') if negative else ('input_delivery','liftoff_input','frames','events','feedback','inputs','samples','plant','navigation','trajectory_samples')
                checks={k:actual[k]==expected[k] for k in fields}
                checks['original_state']=all(actual['state'][k]==expected['state'][k] for k in (*FIELDS,'interrupt_lines','as512_navigation'))
                if navigation_config and navigation_config.get('request_driven_resolvers'):
                    checks['resolver_mux']=actual['state']['resolver_mux']==expected['state']['resolver_mux']
                    checks['counter_test']=actual['state']['counter_test']==expected['state']['counter_test']
                diagnostics=bridge.diagnostics();checks['acknowledged']=diagnostics['commands_sent']==diagnostics['commands_confirmed'] and not diagnostics['recent_failures']
                checks['healthy']=all(s['paused'] and not s['fault'] for s in bridge.states.values())
                report.update(passed=all(checks.values()),checks=checks,matched_frames=record_count(actual.get('frames',actual.get('last_frames',[]))),navigation_boundaries=actual['step']+1 if negative else record_count(actual['inputs']),
                              diagnostics=diagnostics,isolation=isolation.evidence(core),final_computers=bridge.states)
                if negative:
                    report.update(negative_test_passed=report['passed'],flight_execution_passed=False,
                                  matched_final_boundary_frames=report.pop('matched_frames'))
    except Exception as error:
        report['error']=str(error);report['validation_context']=getattr(error,'validation_context',None)
    finally:
        if bridge is not None:
            report.setdefault('diagnostics',bridge.diagnostics())
            report.setdefault('final_computers',bridge.states)
        report['source_identity']=before
        try:
            report['model_inventory_unchanged']=model_before==acceptance.model_source_identity()
            report['sources_unchanged']=before==hashes() and report['model_inventory_unchanged']
        except OSError as error:
            report['sources_unchanged']=False;report['source_identity_error']=str(error)
        report['passed'] &= report['sources_unchanged']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--steps',type=int,default=1500);p.add_argument('--vehicle-config',type=Path);p.add_argument('--navigation-config',type=Path);p.add_argument('--preflight-gmt',type=float,default=20000.)
    for n in ('runtime','build','output'):p.add_argument('--'+n,required=True)
    p.add_argument('--expect-le50',action='store_true',help='Negative diagnostic: require original LE50 halt and zeroed commands; not a successful flight')
    p.add_argument('--expect-resolver-rejection',action='store_true',help='Require unsupported yaw-backup mode rejection after pad liftoff; not successful flight')
    p.add_argument('--compact-records',action='store_true',help='Preserve exact ordered trace hash/count and bounded tail instead of retaining every row')
    p.add_argument('--suppress-unchanged-inputs',action='store_true')
    p.add_argument('--batch-steps',action='store_true')
    a=p.parse_args();r=run(a.runtime,a.build,a.output,a.steps,json.loads(a.vehicle_config.read_text()) if a.vehicle_config else None,json.loads(a.navigation_config.read_text()) if a.navigation_config else None,a.preflight_gmt,a.expect_le50,a.expect_resolver_rejection,a.compact_records,a.suppress_unchanged_inputs,a.batch_steps)
    print(json.dumps({k:v for k,v in r.items() if k not in ('source_identity','final_computers')},indent=2));raise SystemExit(not r['passed'])
