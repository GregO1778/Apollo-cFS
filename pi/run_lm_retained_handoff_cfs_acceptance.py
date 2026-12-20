"""Live original P12 endpoint to paired CM/LM coast, with cFS replay.

This is the retained-vehicle handoff gate; it does not claim rendezvous/docking.
CM begins from the declared pre-P12 synthetic reference, LM keeps its real burn.
"""
import argparse,json
from pathlib import Path
from lm_cm_retained_handoff import prepare_cm,attach

def flight(bridge=None,progress=None,*,docking=False,cm_configuration=None,depart_after_docking=False,fast_cfs=False):
    if type(fast_cfs) is not bool or fast_cfs and bridge is None:raise ValueError("Fast cFS mode requires an explicit live bridge")
    if type(depart_after_docking) is not bool or depart_after_docking and not docking:raise ValueError("Departure requires explicit continuous docking")
    if type(docking) is not bool:raise ValueError("Explicit docking selection required")
    if cm_configuration is not None:
        import copy
        from lm_cm_retained_handoff import dap_mass_word
        cm_configuration=copy.deepcopy(cm_configuration);dap_mass_word(cm_configuration)
    import original_runtime,lm_control_data
    from lm_powered_acceptance import run_ascent,assess_ascent
    original_computer=original_runtime.Computer;original_engine=lm_control_data.ascent_engine_configuration
    cm=None
    def configured(control='pgns'):
        c=original_engine(control);c['command_acquisition']='maintained_on';return c
    lm_control_data.ascent_engine_configuration=configured
    try:
        if bridge is None:
            from isolated_agc import IsolatedAgc
            cm=IsolatedAgc('Artemis072');last=prepare_cm(cm,cm_configuration)
        else:
            from lm_cfs_cm_preparation import PreparedLm
            lm=PreparedLm(bridge,cm_configuration,fast_cfs=fast_cfs);cm=lm.prepared_cm;last=lm.cm_last_frame
            if fast_cfs:
                for computer in (lm,cm):computer.bulk_sensor_feedback=True;computer.parallel_barriers=True
            def factory(program):
                if program!='Luminary210':raise ValueError('Prepared original LM required')
                return lm
            original_runtime.Computer=factory
        def continuation(lm,model,coupling,raw,context):
            if docking:
                from lm_retained_approach import continue_flight
                return continue_flight(cm,last,lm,model,coupling,raw,context,progress,cm_configuration=cm_configuration,depart_after_docking=depart_after_docking)
            active=attach(cm,lm,model,coupling,raw,context,last,cm_configuration=cm_configuration)
            before=active.plant.snapshot()
            for _ in range(500):active.link.step()
            after=active.plant.snapshot();link=active.link.snapshot()
            checks=dict(active.checks,physical_coast=after['seconds']>before['seconds'],same_computers=link['cm_cycles']==link['lm_cycles'],original_output_retained=after['lm_output_sequence']>before['lm_output_sequence'],healthy=active.link.fault is None)
            return dict(passed=all(checks.values()),checks=checks,before=before,after=after,link=link,sensor_wait_s=active.sensor_wait_s,cm_state=cm.status(),lm_state=lm.status())
        r=run_ascent(.02,progress,continuous_epoch=True,continuation=continuation);r['acceptance']=assess_ascent(r)
        return dict(passed=r['acceptance']['passed'] and r['continuation']['passed'],flight=r,historical_trajectory_validated=False,scope='Actual original-powered LM retained through continuous CM/LM approach and hard docking; synthetic CM initialization' if docking else 'Actual original-powered LM retained into shared CM/LM ten-second coast; synthetic CM initialization, not docking')
    finally:
        original_runtime.Computer=original_computer;lm_control_data.ascent_engine_configuration=original_engine
        if bridge is None and cm is not None:cm.close()

def compare(a,b):
    from run_cm_rendezvous_cfs_acceptance import CPU_FIELDS,register_word
    a=a['flight'];b=b['flight'];checks={}
    for k in ('trace','vehicle','acceptance','mission_context'):checks['ascent_'+k]=a[k]==b[k]
    a=a['continuation'];b=b['continuation']
    for k in ('passed','checks','before','after','sensor_wait_s'):checks['handoff_'+k]=a[k]==b[k]
    for k in ('boundaries','fault','phase','output_sha256','cm_cycles','lm_cycles'):checks['link_'+k]=a['link'][k]==b['link'][k]
    for n in ('cm_state','lm_state'):
        for k in CPU_FIELDS:
            valid=k in a[n] and k in b[n]
            if valid and k in ('pc','a','l','q','eb','fb'):
                try:valid=register_word(a[n][k])==register_word(b[n][k])
                except ValueError:valid=False
            elif valid:valid=a[n][k]==b[n][k]
            checks[n+'_'+k]=valid
    return checks

def main(runtime,build,output):
    from run_lm_reference_clock_cfs_acceptance import run
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    native=flight();(out/'native.json').write_text(json.dumps(native,indent=2)+'\n');checks=dict(native=native['passed'])
    actual=run(runtime,out/'cfs',initializer=lambda c:flight(c.bridge),result_name='handoff',build=build,prepare=False)
    checks['cfs']=actual['passed']
    if actual['passed']:checks.update(compare(native,actual['handoff']))
    report=dict(passed=all(checks.values()),checks=checks,historical_trajectory_validated=False,complete_docking=False)
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n');return report

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for n in ('runtime','build','output'):p.add_argument('--'+n,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(r),flush=True);raise SystemExit(not r['passed'])
