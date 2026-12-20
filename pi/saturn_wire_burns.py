"""Independent LVDC wire replay through injection. No mission state substitution."""
from collections import Counter
import json
import math
from flight_trace import TraceRecords
from lvda_switch_selector import SwitchSelector, STAGE_MASK
from lvdc_downlink_history import Decoder
from saturn_sequence_acceptance import STAGES
from audit_connected_staging import separation_history
from saturn_phase_validation import assess


def burns(events):
    result = []
    last = -1
    for index, event in enumerate(events, 1):
        cycle = event['cycle']
        if type(cycle) is not int or cycle <= last or event['sequence'] != index:
            raise ValueError('Unordered selector stream')
        last = cycle
        if STAGES[event['stage_mask']] != 'SIVB':
            continue
        port = event['address']
        edge = dict(sequence=index, seconds=cycle*168/2048000, address=port)
        if port == 0o23:
            if result and not result[-1]['cutoffs']:
                raise ValueError('Repeated start while firing')
            result.append(dict(start=edge, cutoffs=[]))
        elif port in (0o115,0o54):
            if not result:
                raise ValueError('Cutoff before start')
            result[-1]['cutoffs'].append(edge)
    return result


def correlate(events, plant):
    predicted = burns(events)
    prop = plant['propulsion']
    starts = [e for e in prop['events'] if e['kind']=='engine_start' and e['stage']=='SIVB']
    stops = prop['stages']['SIVB']['shutdowns']
    if len(predicted)!=len(starts) or len(stops)!=len(predicted):
        raise ValueError('Incomplete burn history')
    for n,(burn,start,stop) in enumerate(zip(predicted,starts,stops),1):
        if not burn['cutoffs'] or stop['reason']!='selector' or stop['burn_number']!=n:
            raise ValueError('No selector cutoff')
        for edge,actual in ((burn['start'],start),(burn['cutoffs'][0],stop)):
            if not math.isclose(edge['seconds'],actual['seconds'],rel_tol=0,abs_tol=1e-8):
                raise ValueError('Physical event differs from first command')
    return predicted


def replay(lines, record, prefix=None, prefix_steps=0):
    trace, decoder = TraceRecords(), Decoder()
    switch = SwitchSelector(STAGE_MASK)
    counts = Counter()
    events, interrupts = [], []
    steps = 0
    announced = False
    matched = None
    for line in lines:
        step, frames = json.loads(line)
        if type(step) is not int or step!=steps+1 or type(frames) is not list:
            raise ValueError('Lost or reordered barrier')
        steps = step
        for frame in frames:
            decoded = decoder.consume(frame)
            trace.append(frame)
            kind = decoded['kind']
            counts[kind] += 1
            if kind=='telemetry_mode':
                announced=True
            elif kind!='hardware_command':
                if not announced:
                    interrupts.append(dict(step=step,frame=frame,mode=decoder.mode))
                announced=False
            switch.consume(dict(frame,address=frame['address'] & 0o177))
            while switch.events:
                e = switch.events.popleft()
                e['sequence']=len(events)+1
                events.append(e)
        if prefix is not None and steps==prefix_steps:
            matched = trace.snapshot()==prefix
    if steps==0 or (prefix is not None and matched is None):
        raise ValueError('Insufficient boundaries')
    report = dict(steps=steps, types=dict(counts), decoder=decoder.status(),
                  trace=trace.snapshot(), prefix_matches=matched,
                  interrupted=interrupts, selectors=events, burns=burns(events),
                  complete=False, four_computer_coverage=False)
    if record.get('passed') is not True:
        report['failure']=record.get('error','Incomplete flight')
        return report
    if record['frames']!=trace.snapshot() or events!=record['events']:
        raise ValueError('Wire digest or selector reconstruction mismatch')
    plant=record['plant']
    if abs(steps/50-plant['seconds'])>.001:
        raise ValueError('Plant clock mismatch')
    report['burns']=correlate(events,plant)
    report['separations']=separation_history(events,record['configuration'],plant['releases'],plant['seconds'])
    report['phases']=assess(record)
    report['complete']=steps==670000 and len(report['burns'])==2 and report['phases']['passed']
    return report
