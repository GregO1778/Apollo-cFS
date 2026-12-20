"""Original FP8 receiver acceptance with synthetic hardware words, not mission data.

GPL-2.0-or-later. Uses DEDA and input adapters; never writes flight memory.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
from original_runtime import OriginalSession
from procedure_schedule import tick, validate, resolve

ROOT = Path(__file__).resolve().parent


def run(procedure):
    procedure = copy.deepcopy(procedure)
    end = validate(procedure)
    if end > 500: raise ValueError('Receiver bench limited to ten simulation seconds')
    events, checks = {}, {}
    for item in procedure['events']:
        if item['computer'] != 'AGS' or item['action'] not in ('input', 'ags_packet', 'deda_buffer'):
            raise ValueError('Receiver bench supports AGS input, downlink and DEDA only')
        if item['action'] == 'ags_packet' and item['address'] != 0o17:
            raise ValueError('Receiver bench only supports downlink packets')
        events.setdefault(tick(item['at']), []).append(item)
    for item in procedure['checks']:
        if item['computer'] != 'AGS': raise ValueError('Receiver bench checks AGS only')
        checks.setdefault(tick(item['at']), []).append(item)
    report = {'passed': False, 'synthetic_receiver_test': True,
        'full_navigation_initialization_validated': False, 'full_mission_validated': False,
        'procedure_sha256': hashlib.sha256(json.dumps(procedure,sort_keys=True).encode()).hexdigest(),
        'events': [], 'checks': []}
    session = OriginalSession()
    try:
        state = session.command({'command':'load','program':'FP8'})
        for sequence in range(end+1):
            if sequence: state = session.command({'command':'synchronize','seconds':.02})
            for check in checks.get(sequence, []):
                actual = resolve({'state':state},check['path'])
                passed = type(actual) is type(check['equals']) and actual == check['equals']
                report['checks'].append({**check,'actual':actual,'passed':passed})
                if not passed: raise ValueError('Receiver check failed: '+str(check))
            for event in events.get(sequence, []):
                action, address, value = (event[k] for k in ('action','address','value'))
                if action == 'input': command = dict(command='input',channel=address,value=value)
                elif action == 'ags_packet': command = dict(command='ags_signal',signal='downlink',value=value)
                else: command = dict(command='deda_buffer',digits=f'{address:03o}{int(value<0)}{abs(value):05d}')
                state = session.command(command)
                report['events'].append(event)
        report['passed'] = True
    except Exception as exc: report['error'] = str(exc)
    finally:
        if 'state' in locals(): report['final_receiver'] = state['navigation_initialization']
        session.close()
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--procedure',type=Path,default=ROOT/'scenarios/cfs-ags-initialization-receiver.json')
    parser.add_argument('--output',type=Path,default=ROOT/'validation/native-ags-initialization-receiver.json')
    args = parser.parse_args()
    report = run(json.loads(args.procedure.read_text()))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print('PASS: synthetic receiver procedure' if report['passed'] else 'FAIL: '+report['error'])
    return 0 if report['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
