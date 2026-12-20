"""Validated hardware-input schedules shared by the cFS controllers; GPL-2.0-or-later."""
import copy
from fractions import Fraction
import hashlib
import json
import math
from original_cfs_client import TARGETS


def tick(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Finite simulation time required')
    result = Fraction(str(value)) * 50
    if result.denominator != 1 or not 0 <= result <= 180000:
        raise ValueError('Time must be a 20 ms boundary within one hour')
    return int(result)


def validate(procedure):
    if not isinstance(procedure, dict) or set(procedure) != {'name', 'duration', 'events', 'checks'}:
        raise ValueError('Procedure needs name, duration, events and checks only')
    if not isinstance(procedure['name'], str) or not procedure['name'].strip():
        raise ValueError('Procedure name required')
    end = tick(procedure['duration'])
    if not end: raise ValueError('Positive duration required')
    for group in ('events', 'checks'):
        if not isinstance(procedure[group], list) or len(procedure[group]) > 4096:
            raise ValueError('At most 4096 entries per group')
    if not procedure['checks']: raise ValueError('At least one acceptance check required')
    for event in procedure['events']:
        if not isinstance(event, dict) or set(event) != {'at', 'computer', 'action', 'address', 'value'}:
            raise ValueError('Malformed input event')
        if tick(event['at']) >= end: raise ValueError('Input must precede run end')
        name, action, address, value = (event[k] for k in ('computer', 'action', 'address', 'value'))
        if name not in TARGETS or type(address) != int or type(value) != int:
            raise ValueError('Invalid computer or input integers')
        valid = False
        if action == 'input':
            ports, maximum = (17, 0o777777) if name == 'AGS' else (512, 0o377777777 if name == 'LVDC' else 0o77777)
            valid = 0 <= address < ports and 0 <= value <= maximum
        elif action == 'input_bit':
            ports,bits=(17,18) if name=='AGS' else (512,26 if name=='LVDC' else 15)
            valid=0 <= (address & 511) < ports and 0 <= (address >> 9) < bits and value in (0,1)
        elif action == 'pulse'  and name in ('LM', 'CM'):
            valid = 0o32 <= address <= 0o41 and (value in (0, 1, 2, 3) or address <= 0o34 and value in (0o21, 0o23))
        elif action == 'radar_resolver' and name == 'LM':
            valid = address in (0o35,0o36) and -128 <= value <= 128
        elif action == 'optics_batch' and name == 'CM':
            valid = address in (0o35,0o36) and -8 <= value <= 8
        elif action == 'pipa_batch' and name in ('LM', 'CM'):
            valid = 0o37 <= address <= 0o41 and -1000 <= value <= 1000
        elif action == 'shared_cdu' and name == 'LM':
            valid = 0o32 <= address <= 0o34 and value in (-1, 1)
        elif action == 'ags_packet' and name == 'AGS':
            valid = address in (0, 1, 2, *range(0o11, 0o20)) and 0 <= value <= 0o777777
        elif action == 'deda_buffer' and name == 'AGS':
            valid = 0 <= address <= 0o777 and -99999 <= value <= 99999
        elif action == 'radar' and name in ('LM', 'CM'):
            valid = 0 <= address <= 31 and address & 7 in (1, 2, 4, 5, 6, 7) and 0 <= value <= 0o77777
        if not valid: raise ValueError('Unsupported or out-of-range hardware input')
    optical=set()
    for event in procedure['events']:
        if event['action']=='optics_batch':
            key=(tick(event['at']),event['address'])
            if key in optical:raise ValueError('Only one optical batch per axis per barrier')
            optical.add(key)
    if optical and any(e['computer']=='CM' and e['action']=='pulse' and e['address'] in (0o35,0o36) for e in procedure['events']):
        raise ValueError('Optical batch procedure must own the optical counters')
    # One pulse per axis per 20 ms barrier keeps the AGC's 400 Hz FIFO drained.
    shared = set()
    for event in procedure['events']:
        if event['action'] == 'shared_cdu':
            key = (tick(event['at']), event['address'])
            if key in shared: raise ValueError('Only one shared CDU pulse per axis per barrier')
            shared.add(key)
    if shared and any(e['computer'] == 'LM' and e['action'] == 'pulse' and e['address'] <= 0o34 or
                      e['computer'] == 'AGS' and e['action'] in ('input', 'input_bit', 'ags_packet') and (e['address'] & 511) <= 2
                      for e in procedure['events']):
        raise ValueError('Shared CDU procedure must own both angle input paths')
    for check in procedure['checks']:
        if not isinstance(check, dict) or set(check) != {'at', 'computer', 'path', 'equals'}:
            raise ValueError('Check needs at, computer, path and equals')
        if tick(check['at']) > end or check['computer'] not in TARGETS:
            raise ValueError('Invalid check time or computer')
        path = check['path']
        if not isinstance(path, list) or not path or len(path) > 8 or any(
            not (isinstance(p, str) and p or type(p) == int and p >= 0) for p in path):
            raise ValueError('Check path must contain field names or nonnegative indices')
        if type(check['equals']) not in (int, str, bool):
            raise ValueError('Check expected value must be an integer, string or boolean')
    return end


def resolve(sample, path):
    value = sample
    for part in path:
        if isinstance(value, dict) and isinstance(part, str): value = value[part]
        elif isinstance(value, list) and type(part) == int: value = value[part]
        else: raise ValueError('Telemetry path does not match its value type')
    return value


def apply_event(bridge, event):
    if event['action'] != 'shared_cdu':
        return bridge.command(event['computer'], event['action'], event['address'], event['value'])
    if bridge.states['LM']['state']['channel12'] & 0o20:
        raise ValueError('Shared CDU pulses are inhibited during common zero')
    address, count = event['address'], event['value']
    bridge.command('LM', 'pulse', address, 1 if count > 0 else 3)
    # LM X/Y/Z are outer/inner/middle; AGS ports are theta/phi/psi.
    bridge.command('AGS', 'ags_packet', {0o32: 1, 0o33: 0, 0o34: 2}[address], count & 0o777777)


class VehicleProcedure:
    """Checks run on arrival, then events run before the next vehicle interval."""
    def __init__(self, procedure, duration, navigation, enable_receiver, asa_gyro=False, radar_resolver=False):
        self.procedure = copy.deepcopy(procedure)
        self.end = validate(self.procedure)
        if self.end != tick(duration): raise ValueError('Procedure and vehicle durations must match')
        self.events = {}; self.checks = {}
        for event in self.procedure['events']:
            name, action, address = (event[k] for k in ('computer', 'action', 'address'))
            # Prevent a scenario from silently replacing automatically driven wires.
            if action=='input_bit':action='input';address &= 511
            owned = name == 'LM' and (action in ('radar', 'pipa_batch') or
                action == 'pulse' and 0o37 <= address <= 0o41 or action == 'input' and address == 0o33)
            owned |= radar_resolver and name == 'LM' and (action == 'radar_resolver' or action == 'pulse' and address in (0o35,0o36))
            owned |= name == 'AGS' and (action == 'input' and address in (4, 12, 13, 14) or
                action == 'ags_packet' and 0o14 <= address <= 0o16)
            owned |= asa_gyro and name == 'AGS' and (action == 'input' and address in (9,10,11) or action == 'ags_packet' and address in (0o11,0o12,0o13))
            owned |= navigation and name == 'AGS' and (action == 'ags_packet' and address == 0o17 or action == 'input' and address == 15)
            owned |= enable_receiver and name == 'AGS' and (action == 'deda_buffer' or action == 'input' and address == 5)
            if owned: raise ValueError('Procedure conflicts with an automatic vehicle/navigation/receiver input')
            self.events.setdefault(tick(event['at']), []).append(event)
        for check in self.procedure['checks']: self.checks.setdefault(tick(check['at']), []).append(check)
        self.report = {'name': self.procedure['name'], 'passed': False,
            'procedure_sha256': hashlib.sha256(json.dumps(self.procedure, sort_keys=True).encode()).hexdigest(),
            'events': [], 'checks': []}

    def check(self, sequence, states):
        for check in self.checks.get(sequence, []):
            actual = resolve(states[check['computer']], check['path'])
            passed = type(actual) is type(check['equals']) and actual == check['equals']
            self.report['checks'].append({**check, 'actual': actual, 'passed': passed})
            if not passed: raise ValueError('Acceptance check failed: ' + str(check))

    def apply(self, sequence, bridge):
        for event in self.events.get(sequence, []):
            apply_event(bridge, event)
            self.report['events'].append(copy.deepcopy(event))


