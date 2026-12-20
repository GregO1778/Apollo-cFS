"""Compare original AS-512 with propellant-driven feedback in native and Linux cFS hosts."""
import argparse
from contextlib import ExitStack
import copy
import hashlib
import json
import shutil
import tempfile
import time
from pathlib import Path
from cfs_vehicle import Bridge, check_barrier
from cfs_console_service import stop_children
from isolated_cfs import DiagnosticIsolation
from saturn_sequence_acceptance import write_profile, FIELDS, verify, STAGE_MASK
from saturn_propulsion_acceptance import native, boundary
from saturn_propulsion import SaturnPropulsion


def run(runtime, output, translation=None, build=None, configuration=None):
    runtime, output = Path(runtime), Path(output)
    output.mkdir(parents=True, exist_ok=False)
    original = runtime / 'cf/AS512-runtime.tsv'
    before = hashlib.sha256(original.read_bytes()).hexdigest()
    modules={name:(Path(build)/'native/default_cpu1/apps'/name/(name+'.so') if build is not None else runtime/'cf'/(name+'.so'))
             for name in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')}
    watched=[original,*modules.values(),*[runtime/'cf'/(name+'.so') for name in modules]]
    def identities():return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in watched}
    source_identity=identities()
    report = dict(passed=False, full_launch_validated=False, flight_calibration_verified=False,
                  limitation='Synthetic plant parameters and ground liftoff input; no attitude control, aerodynamic or complete circuit model')
    core = bridge = None
    try:
        expected = native(configuration=configuration, translation=translation)
        (output / 'native.json').write_text(json.dumps(expected, indent=2) + '\n')
        with tempfile.TemporaryDirectory(prefix='apollo-as512-cfs-') as directory:
            destination = Path(directory) / 'cpu1'
            shutil.copytree(runtime, destination)
            if build is not None:
                for name in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io'):
                    shutil.copyfile(Path(build)/'native/default_cpu1/apps'/name/(name+'.so'),destination/'cf'/(name+'.so'))
            profile = write_profile(destination / 'cf/AS512-runtime.tsv')
            if profile != expected['profile']:
                raise ValueError('Native/cFS startup profiles differ')
            with (output / 'core.log').open('w') as log, ExitStack() as cleanup:
                isolation = DiagnosticIsolation()
                core = isolation.start(destination, log)
                cleanup.callback(stop_children,[core])
                deadline = time.monotonic() + 30
                while 'OPERATIONAL' not in (output / 'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError('Core startup failed')
                    time.sleep(.1)
                bridge = Bridge()
                cleanup.callback(bridge.close)
                bridge.wait(lambda: len(bridge.states) == 4)
                check_barrier(bridge.states, 0)
                bridge.command('LVDC', 'selector_enable', 0, STAGE_MASK)
                bridge.command('LVDC', 'interrupt_enable', 0, 1)
                events = [];feedback=[]
                if translation is None:
                    plant=SaturnPropulsion(expected['configuration'])
                else:
                    from saturn_translation import SaturnTranslation
                    plant=SaturnTranslation(expected['configuration'],translation)
                plant.ground_ignite()
                for step in range(40000):
                    if step==900:
                        bridge.command('LVDC','input_bit',(25<<9)|0o57,1)
                    actual=copy.deepcopy(bridge.command('LVDC','step',step+1,2)['state'])
                    rows=[]
                    pending=actual['selector']['pending_events']
                    if type(pending) is not int or not 0<=pending<=1024:
                        raise ValueError('Invalid selector queue length')
                    for _ in range(pending):
                        message=bridge.command('LVDC','selector_pop')
                        if not message['wire_available']:raise ValueError('Selector event disappeared')
                        rows.append(dict(stage_mask=message['wire_address'],address=message['wire_value']&127,
                            complemented=bool(message['wire_value']&128),cycle=message['wire_cycle'],sequence=message['wire_sequence']))
                    events.extend(rows)
                    for item in boundary(plant,rows,actual['cycles']):
                        if item['port']!=0o137:raise ValueError('Unexpected propulsion interrupt port')
                        bridge.command('LVDC','interrupt_source',item['bit'],item['level'])
                        feedback.append(item)
                # Final engine state after draining, matching the native runner.
                actual = copy.deepcopy(bridge.states['LVDC']['state'])
                (output / 'cfs-events.json').write_text(json.dumps(events, indent=2) + '\n')
                (output / 'cfs-state.json').write_text(json.dumps(actual, indent=2) + '\n')
                for field in FIELDS:
                    if actual[field] != expected['state'][field]:
                        raise ValueError(f"Native/cFS divergence: {field}: cFS={actual[field]!r}, native={expected['state'][field]!r}")
                if actual['interrupt_lines'] != expected['interrupt_lines']:
                    raise ValueError('Native/cFS interrupt line mismatch')
                if events != expected['events']:
                    raise ValueError('Native/cFS selector stream differs')
                if feedback != expected['feedback'] or plant.snapshot() != expected['plant']:
                    raise ValueError('Native/cFS propulsion or feedback differs')
                milestones = verify(events, actual)
                if not all(s['paused'] and not s['fault'] for s in bridge.states.values()):
                    raise ValueError('Lost paused fault-free boundary')
                diagnostics=bridge.diagnostics()
                if diagnostics['commands_sent']!=diagnostics['commands_confirmed'] or diagnostics['recent_failures']:
                    raise ValueError('Unconfirmed cFS commands')
                report.update(passed=True, diagnostics=diagnostics, interrupt_lines=actual['interrupt_lines'], matched_events=len(events), milestones=milestones,
                              profile=profile, plant=plant.snapshot(), feedback=feedback, all_paused=True, isolation=isolation.evidence(core))
                (output / 'cfs-events.json').write_text(json.dumps(events, indent=2) + '\n')
                (output / 'cfs-state.json').write_text(json.dumps(actual, indent=2) + '\n')
            bridge.close()
            bridge = None
            stop_children([core])
            core = None
    except Exception as error:
        report['error'] = str(error)
    finally:
        if bridge:
            bridge.close()
        if core:
            stop_children([core])
        report['original_image_unchanged'] = hashlib.sha256(original.read_bytes()).hexdigest() == before
        report['source_identity']=source_identity
        report['sources_unchanged']=source_identity==identities()
        report['passed'] &= report['original_image_unchanged'] and report['sources_unchanged']
        (output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--build', type=Path)
    parser.add_argument('--translation-bench', action='store_true')
    parser.add_argument('--configuration', type=Path)
    args = parser.parse_args()
    from saturn_translation import bench_translation
    result = run(args.runtime, args.output, bench_translation() if args.translation_bench else None, build=args.build, configuration=json.loads(args.configuration.read_text()) if args.configuration else None)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['passed'] else 1)
