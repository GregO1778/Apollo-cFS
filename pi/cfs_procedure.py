"""Repeatable, telemetry-checked procedures for the original cFS computers.

GPL-2.0-or-later. This is a new harness, not VirtualAGC's historical PTC.
Times are simulation seconds; no memory patches or implicit command retries.
"""
import argparse
import copy
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path
from cfs_vehicle import Bridge, check_barrier
from original_cfs_client import TARGETS
from navigation_link import NavigationLink
from cdu_zero_link import CduZeroLink


from procedure_schedule import tick, validate, resolve, apply_event


def run(procedure, bridge_factory=Bridge, navigation=False, capture_checkpoints=False):
    procedure = copy.deepcopy(procedure)
    end = validate(procedure)  # Validate every input before opening the bridge.
    if type(capture_checkpoints) is not bool:raise ValueError('Checkpoint capture must be boolean')
    if type(navigation) is not bool:raise ValueError('Navigation must be boolean')
    if navigation and any(e['computer']=='AGS' and (
        e['action']=='ags_packet' and e['address'] in (0,1,2,0o17) or
        e['action'] in ('input','input_bit') and (e['address']&511) in (0,1,2,4,15)) for e in procedure['events']):
        raise ValueError('Procedure conflicts with automatic downlink/common-zero inputs')
    link=NavigationLink() if navigation else None
    zero=CduZeroLink() if navigation else None
    receiver_history=[];last_receiver=None
    report = {'name': procedure['name'], 'passed': False, 'full_mission_validated': False,
              'procedure_sha256': hashlib.sha256(json.dumps(procedure, sort_keys=True).encode()).hexdigest(),
              'quantum_seconds': .02, 'events': [], 'checks': [], 'last_completed_tick': 0}
    if capture_checkpoints:report['observations']=[]
    events, checks = {}, {}
    for item in procedure['events']: events.setdefault(tick(item['at']), []).append(item)
    for item in procedure['checks']: checks.setdefault(tick(item['at']), []).append(item)
    bridge = bridge_factory()
    try:
        bridge.wait(lambda: len(bridge.states) == 4)
        check_barrier(bridge.states, 0)
        if any(s['cycles'] for s in bridge.states.values()):
            raise ValueError('Procedure requires freshly started, paused cFS computers')
        report['initial_computers'] = copy.deepcopy(bridge.states)
        if link:bridge.command('LM','navigation_enable')
        for sequence in range(end + 1):
            if sequence:
                for name in TARGETS: bridge.command(name, 'step', sequence, 2)
                check_barrier(bridge.states, sequence)
                report['last_completed_tick'] = sequence
            if link:
                zero.deliver(bridge.states['LM']['state'],Fraction(sequence,50),
                             lambda axis:bridge.command('AGS','ags_packet',axis,0))
                while True:
                    state=bridge.command('LM','navigation_pop')
                    if not state['navigation_available']:break
                    link.transmit(state['navigation_word'],state['navigation_cycle'])
                def receive(word):
                    if not bridge.states['AGS']['state']['discrete_inputs']&0o200000:return -2
                    bridge.command('AGS','ags_packet',0o17,word)
                    return 0
                link.deliver(Fraction(sequence,50),receive)
                from navigation_receipt import append_receipt
                append_receipt(receiver_history,bridge.states['AGS']['state'],bridge.states['LM']['state']['pgns_initialization']['ags_transfer_words'])
                receiver=bridge.states['AGS']['state']['navigation_initialization']
                signature=(receiver['word_count'],receiver['data_received_flag'],receiver['initialize_flag'])
                if signature!=last_receiver:
                    receiver_history.append(dict(at=sequence/50,receiver=copy.deepcopy(receiver),
                        source=copy.deepcopy(bridge.states['LM']['state']['pgns_initialization']['ags_transfer_words'])))
                    last_receiver=signature
            # Assertions observe arrival at the barrier BEFORE same-time inputs.
            if capture_checkpoints and sequence in checks:
                report['observations'].append(dict(at=sequence/50,computers=copy.deepcopy(bridge.states)))
            for check in checks.get(sequence, []):
                actual = resolve(bridge.states[check['computer']], check['path'])
                passed = type(actual) is type(check['equals']) and actual == check['equals']
                report['checks'].append({**check, 'actual': actual, 'passed': passed})
                if not passed: raise ValueError('Acceptance check failed: ' + str(check))
            for event in events.get(sequence, []):
                apply_event(bridge, event)
                report['events'].append(event)
        report['passed'] = True
    except Exception as exc:
        report['error'] = str(exc)
    finally:
        if link:report.update(navigation=link.snapshot(),cdu_zero=zero.snapshot(),receiver_history=receiver_history,
                              full_navigation_initialization_validated=False)
        failures = []
        for name in TARGETS:
            try: bridge.command(name, 'pause')
            except Exception as exc: failures.append(name + ': ' + str(exc))
        report['all_computers_paused'] = not failures and len(bridge.states) == 4 and all(s['paused'] == 1 for s in bridge.states.values())
        if failures: report['cleanup_errors'] = failures
        report['passed'] = report['passed'] and report['all_computers_paused']
        report['final_computers'] = copy.deepcopy(bridge.states)
        bridge.close()
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('procedure', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--initialization-record',type=Path,
                        help='Verify a dual-AGC initialization export against its input record before connecting')
    parser.add_argument('--navigation',action='store_true',help='Connect original LM downlink and common zero to AGS at 20 ms barriers')
    args = parser.parse_args()
    try:
        raw=args.procedure.read_bytes();proof=None
        if args.initialization_record:
            from navigation_initialization import verify_record
            proof=verify_record(raw,args.initialization_record.read_bytes())
        result = run(json.loads(raw),navigation=args.navigation)
        if proof:result['initialization_provenance']=proof
    except Exception as exc: result = {'passed': False, 'full_mission_validated': False, 'error': str(exc)}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print('PASS; all computers paused' if result['passed'] else 'FAIL: ' + result.get('error', 'Cleanup failed'))
    return 0 if result['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
