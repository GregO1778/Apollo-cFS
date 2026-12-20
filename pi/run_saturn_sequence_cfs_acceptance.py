"""Compare original AS-512 sequencing in native and isolated Linux cFS hosts."""
import argparse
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
from saturn_sequence_acceptance import native, write_profile, INPUTS, FIELDS, verify, STAGE_MASK


def run(runtime, output):
    runtime, output = Path(runtime), Path(output)
    output.mkdir(parents=True, exist_ok=False)
    original = runtime / 'cf/AS512-runtime.tsv'
    before = hashlib.sha256(original.read_bytes()).hexdigest()
    report = dict(passed=False, full_launch_validated=False, flight_calibration_verified=False,
                  limitation='Synthetic external inputs; original flight sequencing, not a calibrated Saturn flight')
    core = bridge = None
    try:
        expected = native()
        (output / 'native.json').write_text(json.dumps(expected, indent=2) + '\n')
        with tempfile.TemporaryDirectory(prefix='apollo-as512-cfs-') as directory:
            destination = Path(directory) / 'cpu1'
            shutil.copytree(runtime, destination)
            profile = write_profile(destination / 'cf/AS512-runtime.tsv')
            if profile != expected['profile']:
                raise ValueError('Native/cFS startup profiles differ')
            with (output / 'core.log').open('w') as log:
                isolation = DiagnosticIsolation()
                core = isolation.start(destination, log)
                deadline = time.monotonic() + 30
                while 'OPERATIONAL' not in (output / 'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError('Core startup failed')
                    time.sleep(.1)
                bridge = Bridge()
                bridge.wait(lambda: len(bridge.states) == 4)
                check_barrier(bridge.states, 0)
                bridge.command('LVDC', 'selector_enable', 0, STAGE_MASK)
                events = []
                for step in range(40000):
                    second = step // 50
                    if step % 50 == 0 and second in INPUTS:
                        port, bit = INPUTS[second]
                        bridge.command('LVDC', 'input_bit', (bit << 9) | port, 1)
                    actual = copy.deepcopy(bridge.command('LVDC', 'step', step + 1, 2)['state'])
                    if (step + 1) % 50:
                        continue
                    for _ in range(1025):
                        message = bridge.command('LVDC', 'selector_pop')
                        if not message['wire_available']:
                            break
                        events.append(dict(stage_mask=message['wire_address'],
                                           address=message['wire_value'] & 127,
                                           complemented=bool(message['wire_value'] & 128),
                                           cycle=message['wire_cycle'], sequence=message['wire_sequence']))
                    else:
                        raise ValueError('Unbounded selector event drain')
                # Final engine state after draining, matching the native runner.
                actual = copy.deepcopy(bridge.states['LVDC']['state'])
                (output / 'cfs-events.json').write_text(json.dumps(events, indent=2) + '\n')
                (output / 'cfs-state.json').write_text(json.dumps(actual, indent=2) + '\n')
                for field in FIELDS:
                    if actual[field] != expected['state'][field]:
                        raise ValueError(f"Native/cFS divergence: {field}: cFS={actual[field]!r}, native={expected['state'][field]!r}")
                if events != expected['events']:
                    raise ValueError('Native/cFS selector stream differs')
                milestones = verify(events, actual)
                if not all(s['paused'] and not s['fault'] for s in bridge.states.values()):
                    raise ValueError('Lost paused fault-free boundary')
                report.update(passed=True, matched_events=len(events), milestones=milestones,
                              profile=profile, all_paused=True, isolation=isolation.evidence(core))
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
        report['passed'] &= report['original_image_unchanged']
        (output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    result = run(args.runtime, args.output)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['passed'] else 1)
