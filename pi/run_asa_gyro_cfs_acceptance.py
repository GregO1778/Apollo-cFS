"""Compare original FP8 gyro delivery in native and isolated cFS execution."""
import argparse,copy,json,time
from pathlib import Path
from original_fleet import OriginalFleet
from cfs_vehicle import Bridge,vehicle_slice,check_barrier
from cfs_console_service import stop_children
from isolated_cfs import DiagnosticIsolation
from lunar_environment import LunarEnvironment

CONFIG={'asa_gyro_calibration':{'bias_rad_s':[1e-6,-2e-6,3e-6],'scale_error':[.001,0,-.001]},
        'body_rate_rad_s':[.001,-.002,.003],'body_rate_start_s':.01}
FIELDS=('cycles','pc','a','q','index','overflow','halt','ports')

def run(runtime,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    report=dict(passed=False,comparisons=[],flight_alignment_validated=False)
    fleet=None;bridge=None;core=None
    try:
        fleet=OriginalFleet();fleet.command({'command':'load'})
        fleet.command({'command':'connect_vehicle','configuration':CONFIG})
        expected=[]
        for i in range(50):
            s=fleet.command({'command':'step','seconds':.02})
            expected.append(copy.deepcopy(s))
        fleet.close();fleet=None
        (output/'native.json').write_text(json.dumps(expected,indent=2)+'\n')
        with (output/'core.log').open('w') as log:
            isolation=DiagnosticIsolation();core=isolation.start(Path(runtime),log)
            deadline=time.monotonic()+30
            while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Core startup failed')
                time.sleep(.1)
            bridge=Bridge();bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
            model=LunarEnvironment(CONFIG)
            for i,native in enumerate(expected,1):
                model=vehicle_slice(bridge,copy.deepcopy(model),i)
                actual=bridge.states['AGS']['state'];wanted=native['computers']['FP8']
                for field in FIELDS:
                    if actual[field]!=wanted[field]:raise ValueError('AGS divergence: '+field+' at '+str(i))
                if actual['gyro_inputs_xyz'] != [wanted['input_ports'][j] for j in (11,9,10)]:
                    raise ValueError('Gyro register mismatch at '+str(i))
                if model.snapshot()!=native['vehicle']:raise ValueError('Vehicle model mismatch')
                report['comparisons'].append(dict(sequence=i,gyro_inputs_xyz=actual['gyro_inputs_xyz'],pulses=model.snapshot()['asa_gyro']['pulses_xyz']))
            for name in bridge.states:bridge.command(name,'pause')
            report['all_paused']=all(s['paused'] for s in bridge.states.values())
            report['passed']=report['all_paused'] and len(report['comparisons'])==50
            report['isolation']=isolation.evidence(core)
    except Exception as exc:report['error']=str(exc)
    finally:
        if fleet:fleet.close()
        if bridge:bridge.close()
        if core:stop_children([core]);report['core_stopped']=core.poll() is not None;report['passed'] &= report['core_stopped']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();r=run(a.runtime,a.output);print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
