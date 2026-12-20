"""Reconstruct nominal stage timing from original Pi output and compare to the connected simulation."""
import json
from pathlib import Path
from flight_trace import TraceRecords
from lvda_switch_selector import SwitchSelector, STAGE_MASK
from mission_wire_history import verify, CLOCKS
from segmented_recording import iter_lines
from saturn_sequence_acceptance import STAGES


def separation_history(events, config, releases, duration):
    stages = config['propulsion']['stages']
    if any('separation_power' in stages[k] for k in ('SIC', 'SII')) or 'aft_interstage_power' in config['propulsion']:
        raise ValueError('Power-dependent timing requires circuit evidence')
    contacts = {('SIC', 0o157): 'SIC', ('SIC', 0o122): 'SIC',
                ('SII', 0o42): 'SII_AFT', ('SII', 0o2): 'SII'}
    predicted = {}
    for event in events:
        stage = STAGES[event['stage_mask']]
        name = contacts.get((stage, event['address']))
        if name is None or name in predicted:
            continue
        seconds = event['cycle'] * CLOCKS['LVDC'][0] / CLOCKS['LVDC'][1]
        due = seconds + stages[stage]['separation_delay_s']
        if due <= duration:
            predicted[name] = dict(name=name, selector_sequence=event['sequence'],
                                   address_octal=format(event['address'], '03o'),
                                   command_s=seconds, expected_s=due)
    actual = [r for r in releases if r['name'] in contacts.values()]
    if list(predicted) != [r['name'] for r in actual]:
        raise ValueError('Stage release missing, duplicated or out of order')
    for r in actual:
        item = predicted[r['name']]
        if not abs(item['expected_s'] - r['seconds']) <= 1e-8:
            raise ValueError('Stage response time mismatch')
        item['observed_s'] = r['seconds']
    return list(predicted.values())


def check(directory):
    p = Path(directory)
    history, = (p/'records').glob('*.segments.json')
    ledger = verify(history)
    summary = json.loads((p/'summary.json').read_bytes())
    result = json.loads((p/'plant.json').read_bytes())
    vehicle = json.loads((p/'vehicle.json').read_bytes())
    takeover = summary['mode'] in ('takeover', 'mission')
    if takeover:
        from saturn_cmc_handoff_evidence import assess
        audit = assess(result)
        if not audit['passed']:
            raise ValueError(str(audit['failures']))
    if (ledger != summary['history'] or not ledger['output_counts_reconciled']
            or ledger['barriers'] != summary['steps'] or not (takeover or summary['mode'] == 'normal')
            or not result['passed'] or (not takeover and vehicle != result['configuration'])
            or (not takeover and result['navigation_configuration'] != json.loads((p/'nav.json').read_bytes()))):
        raise ValueError('Capture/configuration mismatch')
    trace = TraceRecords()
    cm_trace = TraceRecords()
    snapshots = []
    counts = [0, 0, 0]
    channel = 0
    selector = SwitchSelector(STAGE_MASK)
    events = []
    for line in iter_lines(history):
        record = json.loads(line)
        if record['kind'] != 'barrier':
            continue
        if takeover:
            row = record['state']
            for x in row['frames']['CM']:
                cm_trace.append(x)
                port, word = x['address'], x['value']
                if port == 0o12:
                    channel = word
                    if not word & 32:
                        counts = [0, 0, 0]
                elif 124 <= port <= 126 and channel & 56 == 32 and vehicle['cm_control']['dac']['powered']:
                    counts[port-124] += (word & 16383) * (-1 if word & 16384 else 1)
            if len(snapshots) < 4:
                phase = ('before','controlled','neutral','after')[len(snapshots)]
                state = result[phase]
                if round(state['seconds'] * 50) == row['sequence']:
                    receiver = state['cm_control']['receiver']
                    if (receiver['sequence'] != cm_trace.count or receiver['counts'] != counts
                            or receiver['channel12'] != channel):
                        raise ValueError('CMC receiver mismatch during '+phase)
                    snapshots.append(dict(phase=phase, barrier=row['sequence'], counts=counts[:],
                                          channel12=channel, source=state['cm_control']['source']))
        for frame in record['state']['frames']['LVDC']:
            trace.append(frame)
            selector.consume(dict(frame, address=frame['address'] & 0o177))
            while selector.events:
                event = selector.events.popleft()
                event['sequence'] = len(events)+1
                events.append(event)
    if trace.snapshot() != result['wire' if takeover else 'frames'] or events != result['events']:
        raise ValueError('Plant input stream or selector command mismatch')
    if takeover and (cm_trace.snapshot() != result['cm_wire'] or len(snapshots) != 4):
        raise ValueError('Incomplete CMC handoff')
    plant = result['after' if takeover else 'plant']
    if plant['fault'] or not abs(plant['seconds'] - summary['steps']/50) < 0.001:
        raise ValueError('Plant fault or clock mismatch')
    releases = separation_history(events, vehicle, plant['releases'], plant['seconds'])
    tower = vehicle.get('tower', {})
    delay = tower.get('automatic_crew_after_aft_release_s')
    aft = next((r for r in releases if r['name'] == 'SII_AFT'), None)
    observed = [r['seconds'] for r in plant['releases'] if r['name'] == 'TOWER']
    due = None
    if delay is not None and aft:
        due = aft['expected_s'] + delay + tower['release_delay_s']
    if due is not None and due <= plant['seconds']:
        if len(observed) != 1 or not abs(observed[0]-due) < 1e-7:
            raise ValueError('Nominal crew tower response mismatch')
    elif observed:
        raise ValueError('Unexpected tower release')
    return dict(cmc_handoff=snapshots, crew_tower_release_s=observed, lvdc_frames=trace.count, ordered_sha256=trace.snapshot()['ordered_sha256'],
                barriers=ledger['barriers'], commands=len(events), releases=releases,
                complete_mission=False, historical_qualification=False)

