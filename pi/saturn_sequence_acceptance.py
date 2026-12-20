"""Original AS-512 sequencing acceptance with synthetic external plant inputs.

This does not validate a Saturn trajectory. Only the modern startup harness is
changed; archived flight words remain word-for-word intact in decoded memory.
"""
import argparse
import hashlib
import json
import tempfile
from pathlib import Path
from original.lvdc_image import read_tsv, write_tsv
from original_runtime import Computer, ROOT
from lvda_switch_selector import STAGE_MASK

FOLDER = ROOT / 'programs/AS512'
# Source: LIFT-OFF_SEARCH (PIO 057, DI24), GFP_DATA_PACK interrupt definitions.
# Times are deliberately synthetic test inputs, not reconstructed Apollo events.
INPUTS = {18: (0o57, 25), 180: (0o137, 18),
          550: (0o137, 19), 710: (0o137, 17)}
STAGES = {0o2000000: 'SIC', 0o4000000: 'SII',
          0o10000000: 'SIVB', 0o40000000: 'IU'}
FIELDS = ('cycles', 'pc', 'a', 'q', 'instructions', 'output_writes',
          'failure', 'last_instruction', 'pio_channel', 'selector')


def write_profile(path, folder=FOLDER):
    """Install a four-instruction modern prolog in unoccupied archive space.

    Uses the existing CDS, STO and entry HOP instructions, avoiding relocation
    of any flight code or literal pool. A free residual datum supplies FMDI:
    nonrepeatable, Cape, selectors driven, all four stage masks enabled.
    """
    folder = Path(folder)
    path = Path(path)
    if path.resolve() in {(folder / n).resolve() for n in ('LVDC-AS512.tsv', 'AS512-runtime.tsv', 'yaASM.tsv')}:
        raise ValueError('Startup profile must not replace a source image')
    archive = read_tsv(folder / 'LVDC-AS512.tsv')
    memory = read_tsv(folder / 'AS512-runtime.tsv')
    if not all(memory.get(k) == v for k, v in archive.items()):
        raise ValueError('Runtime does not preserve the AS-512 archive')
    # Fail closed if the supplied modern harness has changed.
    expected = (0o17256, 0o11477, 0o11727, 0o1233, 0o15620)
    boot = tuple(memory.get((0, 0, 0, i)) for i in range(5))
    if boot != expected:
        raise ValueError('Unrecognized AS-512 startup harness: ' + repr(boot))
    slots = [a for a in range(0o200, 0o400)
             if all((m, 0o17, s, a) not in memory
                    for m in (2, 3) for s in range(3))]
    if not slots:
        raise ValueError('No free residual startup datum')
    literal = slots[0]
    # O134 is left-justified assembler notation; runtime is 0134000000 >> 1.
    flags = memory[2, 0o17, 2, 0o217] | memory[2, 0o17, 2, 0o236] | STAGE_MASK
    for m in (0, 1):
        for i, word in enumerate((boot[0], 0o17 | 0o20 | (literal << 5), boot[3], boot[4])):
            key = (m, 0, 0, i)
            if key in archive:
                raise ValueError('Startup would overwrite archived flight code')
            memory[key] = word
    for m in (2, 3):
        memory[m, 0o17, 2, literal] = flags
    # GFP_DATA_PACK D.BPT1..4 / D.EPT1..4 define compressed telemetry
    # buffers in module 0, sectors 1..7. Allocate only absent test RAM,
    # including its duplicated module; never fill arbitrary missing memory.
    telemetry_added=0
    for module in (0, 1):
        for sector in range(1, 8):
            for offset in range(256):
                if any((module,sector,syllable,offset) in archive for syllable in range(3)):
                    raise ValueError('Telemetry test RAM overlaps the archive')
                if any((module,sector,syllable,offset) in memory for syllable in (0,1)):
                    raise ValueError('Telemetry test RAM overlaps instructions')
                key=(module,sector,2,offset)
                if key not in memory:
                    memory[key]=0;telemetry_added+=1
    write_tsv(path, memory)
    path = Path(path)
    text = path.read_text()
    path.write_text(text.replace(text.splitlines()[0],
        '# AS-512 archive plus MODERN NONREPEATABLE SELECTOR TEST startup; not flight qualification', 1))
    check = read_tsv(path)
    if not all(check.get(k) == v for k, v in archive.items()):
        raise ValueError('Written profile failed archive verification')
    return dict(archived_words=len(archive), preserved_archived_words=len(archive),
                startup_flags_octal=format(flags, 'o'), literal_offset_octal=format(literal, 'o'),
                image_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                mode='modern nonrepeatable selector test', flight_qualified=False,
                added_zeroed_telemetry_words=telemetry_added,
                telemetry_initialization='synthetic cleared buffers; not historical records')


def verify(events, state):
    if state['failure'] or state['selector']['fault']:
        raise ValueError('Original engine or selector fault')
    if [e['sequence'] for e in events] != list(range(1, len(events) + 1)):
        raise ValueError('Missing or duplicated selector event')
    if any(a['cycle'] >= b['cycle'] for a, b in zip(events, events[1:])):
        raise ValueError('Selector events not strictly time ordered')
    if state['selector']['executed_commands'] != len(events):
        raise ValueError('Selector event count mismatch')
    # Required functions and ordering independently read from GFP_DATA_PACK
    # TB1/TB2/TB3/TB4 selector tables, rather than copied from an output trace.
    required = [('SIC', 0o77), ('SIC', 0o143), ('SIC', 0o156),
                ('SIC', 0o23), ('SIC', 0o157), ('SIC', 0o122),
                ('SII', 0o34), ('SII', 0o7), ('SII', 0o163),
                ('SII', 0o42), ('SII', 0o2), ('SIVB', 0o23)]
    cursor = 0
    matches = []
    for stage, address in required:
        while cursor < len(events) and (STAGES.get(events[cursor]['stage_mask']), events[cursor]['address']) != (stage, address):
            cursor += 1
        if cursor == len(events):
            raise ValueError(f'Missing original command {stage}/{address:o}')
        matches.append(dict(stage=stage, address_octal=format(address, '03o'),
                            seconds=events[cursor]['cycle'] * 168 / 2048000))
        cursor += 1
    return matches


def native():
    computer = Computer('AS512')
    with tempfile.TemporaryDirectory(prefix='apollo-as512-sequence-') as directory:
        base = Path(directory) / 'sequence'
        profile = write_profile(base.with_suffix('.tsv'))
        if computer.lib.cpu_load(str(base).encode()):
            raise ValueError('Original selector profile failed to load')
        computer.command(dict(command='selector_enable', powered_stage_mask=STAGE_MASK))
        events = []
        for second in range(800):
            if second in INPUTS:
                port, bit = INPUTS[second]
                if computer.lib.cpu_input_bit(port, bit, 1):
                    raise ValueError('External test input rejected')
            computer.advance(1, ceil_boundary=True)
            events.extend(computer.command(dict(command='selector_drain'))['events'])
        state = computer.status()
        milestones = verify(events, state)
        return dict(passed=True, profile=profile, events=events,
                    state={k: state[k] for k in FIELDS}, milestones=milestones,
                    external_inputs=[dict(seconds=t, port_octal=format(p, 'o'), bit=b)
                                     for t, (p, b) in INPUTS.items()],
                    full_launch_validated=False, flight_calibration_verified=False,
                    limitation='Synthetic liftoff and engine-out inputs; no coupled Saturn plant or historical trajectory')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = native()
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(f"PASS: {len(result['events'])} original AS-512 selector commands; archive preserved")

