"""Recover interrupted AS512 sender fields from matched instruction observations.

A sender identity cannot change the mode selected on the receiving side.
"""
import hashlib
import json
from pathlib import Path

from as512_position_history import PositionHistory, IMAGE
from flight_trace import TraceRecords
from lvdc_hardware_history import source_manifest
from mission_wire_history import verify
from original.telemetry import definitions, signed_word
from segmented_recording import iter_lines

LISTING = 'b62a9e04577f4d3671e944973d6e03639a67b370ea713ac5f2c7c4ff4532e22b'
SITES = {'4 10 0 002': (26086, 'D.VDCX', 1, 0o451),
         '4 02 0 214': (20351, 'D.VZS', 0, 0o034),
         '6 02 1 364': (36924, 'D.VZS', 0, 0o034),
         '4 01 1 373': (20069, 'D.VYDD', 1, 0o140)}


def location(hop):
    return '%o %02o %o %03o' % (((hop >> 25) & 1) | ((hop << 1) & 6),
                                (hop >> 2) & 15, (hop >> 6) & 1, (hop >> 7) & 255)


def listing():
    source_manifest()
    data = (Path(__file__).parent/'original/programs/AS512/LVDC-AS512.lst').read_bytes()
    if hashlib.sha256(data).hexdigest() != LISTING:
        raise ValueError('Assembly listing changed')
    return data.decode('ascii', errors='replace').split('\n')


def instruction(line):
    address, residual, opcode = line[23:36].split()
    return (int(address, 8) << 5) | (int(residual) << 4) | int(opcode, 8)


def transmission_sites(lines):
    import re
    sites = {}
    for i, send in enumerate(lines):
        if i < 2 or not re.match(r'^     [0-7] [0-7]{2} [01] [0-7]{3} ', send):
            continue
        switch = re.search(r'\bHOP\s+D[.]HTR([0-7])\s*$', lines[i-2])
        load = re.search(r'\bCLA\s+(\S+)\s*$', lines[i-1])
        port = re.search(r'\bPIO\s+([0-7]{3})\s*$', send)
        if not (switch and load and port):
            continue
        address = send[5:15]
        if address in sites:
            raise ValueError('Duplicate transmission site')
        sites[address] = (i+1, load[1], int(switch[1]), int(port[1], 8))
    if any(sites.get(k) != v for k,v in SITES.items()):
        raise ValueError('Missing reference sites')
    return sites


def identify(frame, mode, scale, samples, lines, sites=None):
    tick = frame['cycle']
    tx = samples[tick]
    link = samples[tx['start']]
    site = location(tx['hop'])
    if sites is None:
        sites = transmission_sites(lines)
    if site=='2 03 0 046':
        return table_sender(frame,mode,tx,link,lines)
    if site not in sites:
        raise ValueError('Unsupported telemetry instruction')
    number, name, intended, port = sites[site]
    switch, load, send = lines[number-3:number]
    if (send[5:15] != site or send.split()[10:12] != ['PIO', format(port, '03o')]
            or not load.strip().endswith('CLA     ' + name)
            or not switch.strip().endswith('HOP     D.HTR' + str(intended))):
        raise ValueError('Unexpected TELM expansion')
    returns = {'0 10 1 104': 12932, '0 10 1 116': 12945, '0 10 1 164': 13006, '0 10 1 231': 13059}
    ret = returns.get(location(link['hop']))
    if ret is None or lines[ret-1][5:15] != location(link['hop']):
        raise ValueError('Unknown interrupt return site')
    if (frame['address'] != port or tx['instruction'] != instruction(send)
            or tx['output'] is not True or tx['end'] != tick
            or tx['acc'] != frame['value'] or link['acc'] != tx['acc']
            or link['next'] != tx['hop'] or link['instruction'] != instruction(lines[ret-1])
            or link['instruction'] & 15 != 0):
        raise ValueError('Unmatched interrupt return or PIO')
    current = link
    for _ in range(8192):
        if current['start'] not in samples:
            raise ValueError('Incomplete instruction window')
        prev = samples[current['start']]
        if prev['end'] != current['start'] or prev['start'] >= prev['end']:
            raise ValueError('Broken observation sequence')
        if prev['hop'] == tx['hop'] - 128:
            break
        current = prev
    else:
        raise ValueError('No matching accumulator load')
    if prev['acc'] != tx['acc'] or prev['instruction'] != instruction(load) or prev['next'] != tx['hop']:
        raise ValueError('Accumulator provenance mismatch')
    source, = [d for d in definitions()[(intended << 9) | port] if d['name'] == name]
    scales = source['scales']
    power = scale if name in ('D.VXS','D.VYS','D.VZS') else (scales[0] if len(scales)==1 else None)
    if power is not None and power not in source['scales']:
        raise ValueError('Invalid phase scale')
    return dict(frame=frame, receiver_mode=mode, sender_mode=intended, mode_matches=mode == intended,
                sender_field=name, return_line=ret, listing_line=number, load_cycle=prev['end'], pio_site=site,
                scale=power, units=source['units'], value=None if power is None else signed_word(tx['acc']) * 2.0**(power-25))


def recover(history, observation):
    integrity = verify(history)
    lines = listing()
    sites = transmission_sites(lines)
    evidence = json.loads(Path(observation).read_bytes())
    if evidence['checks'] != dict(wire=True, events=True, samples=True, cm_wire=True):
        raise ValueError('Replay divergence')
    targets = set(evidence['targets'])
    samples = {x['end']: x for x in evidence['records']}
    if not targets or len(samples) != len(evidence['records']) or len(targets) != len(evidence['targets']):
        raise ValueError('Empty or repeated observations')
    trace, phase, results = TraceRecords(), PositionHistory(), []
    for line in iter_lines(history):
        record = json.loads(line)
        if record['kind'] == 'start':
            if record['state']['sources']['LVDC']['image_sha256'] != IMAGE:
                raise ValueError('Wrong flight image')
        elif record['kind'] == 'barrier':
            for frame in record['state']['frames']['LVDC']:
                trace.append(frame)
                phase.consume(frame)
                if frame['cycle'] in targets:
                    results.append(identify(frame, phase.mode, phase.scale, samples, lines, sites))
    if (trace.snapshot() != evidence['wire'] or len(results) != len(targets)
            or {r['frame']['cycle'] for r in results} != targets):
        raise ValueError('Unmatched source output')
    return dict(integrity=integrity, wire_sha256=trace.snapshot()['ordered_sha256'],
                listing_sha256=LISTING, interrupted_transmissions=results,
                receiver_mode_disagreements=sum(not r['mode_matches'] for r in results),
                scope='Matched sender instructions only. Receiver mode history is unchanged.')


def reconcile(history, observation):
    """Reject missing instruction evidence. Never carry inferred modes forward."""
    from lvdc_downlink_history import Decoder
    result = recover(history, observation)
    decoder = Decoder()
    resolved = {x['frame']['sequence']:x for x in result['interrupted_transmissions']}
    trace = TraceRecords()
    announced = False
    rows = []
    for line in iter_lines(history):
        record = json.loads(line)
        if record['kind'] != 'barrier':
            continue
        for frame in record['state']['frames']['LVDC']:
            trace.append(frame)
            event = decoder.consume(frame)
            if event['kind'] == 'telemetry_mode':
                announced = True
                continue
            if event['kind'] == 'hardware_command':
                continue
            if not announced:
                item = resolved.pop(frame['sequence'], None)
                if not item or item['frame'] != frame or event['mode'] != item['receiver_mode']:
                    raise ValueError('Unverified mode gap at sequence '+str(frame['sequence']))
                rows.append(dict(**item, raw_class=event['kind'],
                                 original_candidates=[x['name'] for x in event.get('interpretations', [])]))
            announced = False
    if resolved or trace.snapshot()['ordered_sha256'] != result['wire_sha256']:
        raise ValueError('Instruction evidence does not match mode gaps')
    return dict(wire_sha256=result['wire_sha256'], listing_sha256=LISTING,
                raw_decoder=decoder.status(), recovered=rows, matched_gaps=len(rows),
                receiver_disagreements=result['receiver_mode_disagreements'],
                scope='Offline field correction only for the exact interrupted word. Raw receiver state is preserved.')


COUNTER_PORTS = {0o010: 'X', 0o014: 'Y', 0o004: 'Z'}
ACCEL_SOURCE = '7eafc45d4e05dc08dc538ba0ae1eca91a9d44101aa2b3f7b7ab382ff8aa7b9cd'


def dual_counter(frame, mode):
    """Two independent modulo phases. Never infer an absolute velocity."""
    from lvda_accelerometers import unpack, QUANTUM_M_S
    if mode != 0 or frame['address'] not in COUNTER_PORTS:
        return None
    a, b = unpack(frame['value'])
    return dict(axis=COUNTER_PORTS[frame['address']], cycle=frame['cycle'],
                sequence=frame['sequence'], counts=[a,b],
                lvdc_ticks=frame['cycle']*168,
                phase_m_s=[a*QUANTUM_M_S,b*QUANTUM_M_S], agree=a==b)


def counter_timing(rows):
    """Measure PIO emission intervals without assuming a fixed sampling cadence."""
    result = {}
    previous = None
    for r in rows:
        t = r['lvdc_ticks']
        if t < 0 or (previous and (t <= previous[0] or r['sequence'] <= previous[1])):
            raise ValueError('Unordered counter transmission')
        previous = t, r['sequence']
        axis = result.setdefault(r['axis'], dict(first_tick=t, last_tick=t, max_interval_ticks=0))
        axis['max_interval_ticks'] = max(axis['max_interval_ticks'], t-axis['last_tick'])
        axis['last_tick'] = t
    if set(result) != set(COUNTER_PORTS.values()):
        raise ValueError('Missing counter axis')
    return dict(ticks_per_second=2048000, cycle_ticks=168, axes=result,
                epoch='LVDC cycle zero, transmission time, not sensing time')


def counter_history(history, resolution):
    import collections
    from lvdc_downlink_history import Decoder
    source = Path(__file__).parent/'original/programs/AS512/ACCELEROMETER_READ.lvdc'
    if hashlib.sha256(source.read_bytes()).hexdigest() != ACCEL_SOURCE:
        raise ValueError('Counter layout source changed')
    for port in COUNTER_PORTS:
        if {x['units'] for x in definitions()[port]} != {'.05 M/SEC'}:
            raise ValueError('Unexpected counter units')
    pending = {x['frame']['sequence']:x for x in resolution['recovered']}
    stream = Decoder()
    trace = TraceRecords()
    rows = []
    announced = False
    for line in iter_lines(history):
        record = json.loads(line)
        if record['kind'] != 'barrier':
            continue
        for frame in record['state']['frames']['LVDC']:
            trace.append(frame)
            event = stream.consume(frame)
            if event['kind'] == 'telemetry_mode':
                announced = True
                continue
            if event['kind'] == 'hardware_command':
                continue
            mode = event['mode']
            if not announced:
                tx = pending.pop(frame['sequence'], None)
                if tx is None or tx['frame'] != frame or tx['receiver_mode'] != mode:
                    raise ValueError('Missing instruction match')
                mode = tx['sender_mode']
            sample = dual_counter(frame,mode)
            if sample is not None:
                sample['interrupted'] = not announced
                rows.append(sample)
            announced = False
    if pending or not rows or trace.snapshot()['ordered_sha256'] != resolution['wire_sha256']:
        raise ValueError('Incomplete source history')
    return dict(samples=rows, timing=counter_timing(rows), per_axis=dict(collections.Counter(x['axis'] for x in rows)),
                disagreements=sum(not x['agree'] for x in rows), source=ACCEL_SOURCE,
                wire_sha256=resolution['wire_sha256'], modulus=4096,
                scope='Separate phase readings, not integrated velocities or a calibration claim.')


def report(history, observation):
    """Build an offline receiver report from the actual history and replay."""
    history, observation = Path(history), Path(observation)
    files = [history, observation]
    before = [hashlib.sha256(f.read_bytes()).hexdigest() for f in files]
    result = reconcile(history, observation)
    counters = counter_history(history, result)
    if [hashlib.sha256(f.read_bytes()).hexdigest() for f in files] != before:
        raise ValueError('History or instruction evidence changed')
    return dict(history_sha256=before[0], instruction_sha256=before[1],
                mode_resolution=result, accelerometers=counters,
                full_mission_validated=False)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('history', type=Path)
    parser.add_argument('instruction_evidence', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output must be a new file')
    data = report(args.history, args.instruction_evidence)
    with args.output.open('x', encoding='utf8') as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write('\n')


def table_sender(frame,mode,tx,link,lines):
    # RO30 is a writable instruction slot. Its assembled HOP placeholder
    # is not the executed instruction. Check the actual PIO against
    # V.PIO/V.EOT constants and the interrupt return independently.
    from lvdc_downlink_history import TABLE_CHANNELS
    port=frame['address']
    entries={0o404:3712,0o21:3714,0o414:3738,0o24:3740,
             0o410:3771,0o30:3773,0o41:3797,0o25:3799}
    if port not in entries or port not in TABLE_CHANNELS:
        raise ValueError('Unknown compressed table port')
    n=entries[port]
    # Both return paths occur in the AS-512 connected instruction trace.
    site=location(link['hop'])
    ret={'0 10 1 164':13006,'0 10 1 104':12932}.get(site)
    if not ret or lines[ret-1][5:15]!=site or 'HOP     ' not in lines[ret-1]:
        raise ValueError('Unverified dynamic table PIO return')
    if (lines[6449][5:15]!='2 03 0 046' or 'RO30' not in lines[6449]
        or 'HOP     D.HTR3' not in lines[6447] or 'CLA     V.DATA' not in lines[6448]
        or location(tx['hop'])!='2 03 0 046' or tx['end']!=frame['cycle']
        or link['end']!=tx['start']
        or link['next']!=tx['hop'] or link['instruction']!=instruction(lines[ret-1])
        or tx['output'] is not True or tx['instruction']!=instruction(lines[n-1])
        or ('PIO     '+format(port,'03o')) not in lines[n-1]
        or tx['acc']!=frame['value'] or link['acc']!=tx['acc']):
        raise ValueError('Unverified dynamic table PIO')
    spec=TABLE_CHANNELS[port]
    return dict(frame=frame,receiver_mode=mode,sender_mode=3,mode_matches=mode==3,
                sender_field=spec['group']+('_end' if spec['end_marker'] else '_word'),
                table=spec['table'],return_line=ret,listing_line=n,pio_site='2 03 0 046',
                scale=None,units='raw 26-bit word',value=None,load_cycle=None,
                axis_resolved=False,source_basis='Executed table PIO and return, no inferred table index')
