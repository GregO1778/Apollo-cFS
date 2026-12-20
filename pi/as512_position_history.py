"""AS-512 navigation positions from a complete normal startup wire history.

GFP_DATA_PACK allocates D.VXS/D.VYS/D.VZS at B23. PHASE_INITIALIZATION
right-shifts each by four and announces B27 with D.HTR2, CLA, PIO 020.
The assembler stores a parity placeholder in bit zero of the octal literal.
"""
import hashlib
import json
from pathlib import Path
from mission_wire_history import verify
from segmented_recording import iter_lines
from lvdc_hardware_history import FUNCTIONS, source_manifest
from original.telemetry import signed_word, definitions

IMAGE = '24ec075b3629484c4b01bb71e49f0b30580b5264bb5376bda9f9da4b890f2508'
PHASE = 'aeb3419b1e955589fd9dd85ea3f14da044420612edaa22f65b8dc843ebd5209d'
MARKER = 0o232723270 >> 1
POSITIONS = {0o044:'D.VXS', 0o050:'D.VYS', 0o034:'D.VZS'}


class PositionHistory:
    def __init__(self):
        self.mode = None
        self.scale = 23
        self.announced = False
        self.marker = None
        self.samples = []
        self.missing_mode = []

    def consume(self, f):
        port, value = f['address'], f['value']
        if port & 0o177 == 0o6:
            self.mode = (value >> 20) & 7
            self.announced = True
            return
        if port & 0o177 in FUNCTIONS:
            return
        paired, self.announced = self.announced, False
        if port == 0o20 and value == MARKER and self.mode == 2:
            if not paired or self.marker is not None:
                raise ValueError('Ambiguous position rescale')
            self.marker = f.copy()
            self.scale = 27
        if port in POSITIONS and self.mode == 0:
            if not paired:
                self.missing_mode.append(f.copy())
                return
            self.samples.append(dict(f, field=POSITIONS[port], scale=self.scale,
                                     metres=signed_word(value)*2.0**(self.scale-25)))


def project(history):
    ledger = verify(history)
    root = Path(__file__).resolve().parent/'original/programs/AS512'
    if hashlib.sha256((root/'PHASE_INITIALIZATION.lvdc').read_bytes()).hexdigest() != PHASE:
        raise ValueError('Rescaling definition changed')
    pins = source_manifest()
    for port, field in POSITIONS.items():
        rows = definitions()[port]
        if len(rows)!=1 or (rows[0]['name'],rows[0]['units'],rows[0]['scales']) != (field,'METERS',[23,27]):
            raise ValueError('Position definition mismatch')
    lines = iter_lines(history)
    header = json.loads(next(lines))['state']
    source = header['sources']['LVDC']
    if (source['program']!='AS512' or source['image_sha256'] != IMAGE
            or source['definitions_sha256'] != pins['original/programs/AS512/GFP_DATA_PACK.lvdc']
            or header['initial_cycles']['LVDC'] or header['initial_writes']['LVDC']
            or not ledger['output_counts_reconciled']):
        raise ValueError('Complete verified AS512 startup required')
    positions = PositionHistory()
    count = 0
    for line in lines:
        r = json.loads(line)
        if r['kind'] != 'barrier':
            continue
        for f in r['state']['frames']['LVDC']:
            count += 1
            if f['sequence'] != count:
                raise ValueError('Discontinuous phase evidence')
            positions.consume(f)
    if count != ledger['frames']['LVDC']:
        raise ValueError('Incomplete phase evidence')
    return dict(session=header['session_id'], image_sha256=IMAGE, phase_sha256=PHASE,
                raw_count=count, marker=positions.marker, positions=positions.samples,
                unpaired=positions.missing_mode, calibrated_trajectory=False)

