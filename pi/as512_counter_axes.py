"""AS-512 telemetry counter definitions. No claim about sample age or alignment."""
from functools import lru_cache
from pathlib import Path
from hashlib import sha256
from lvda_accelerometers import PORTS, unpack

ROOT = Path(__file__).parent / 'original/programs/AS512'
DIGEST = 'b62a9e04577f4d3671e944973d6e03639a67b370ea713ac5f2c7c4ff4532e22b'
STORES = {'D.VACX': ('X', 18938), 'D.VACY': ('Y', 18940),
          'D.VACZ': ('Z', 18942), 'D.VAZ1': ('Z', 26847),
          'V.EARY': ('Y', 43292), 'V.EARZ': ('Z', 43294)}


@lru_cache(maxsize=1)
def documents():
    data = (ROOT / 'LVDC-AS512.lst').read_bytes()
    if sha256(data).hexdigest() != DIGEST:
        raise ValueError('Unexpected AS512 listing')
    return data.decode('ascii', errors='replace').split('\n'), (ROOT / 'GFP_DATA_PACK.lvdc').read_text().splitlines()


def attribution(field, line):
    if field not in STORES:
        return None
    listing, pack = documents()
    axis, store = STORES[field]
    port = PORTS['XYZ'.index(axis)]
    if (type(line) is not int or not 0 < line < len(pack)
            or not pack[line-1].strip().startswith('TELD    '+field+',')
            or axis+' ACCELEROMETER READING' not in pack[line]
            or listing[store-2][58:].split()[:2] != ['PIO', format(port,'03o')]
            or listing[store-1][58:].split()[:2] != ['STO', field]):
        raise ValueError('Counter source mismatch')
    return dict(platform_axis=axis, input_port_octal=format(port,'03o'), store_line=store)


def verify(fields):
    pairs = [x for x in fields if x['kind']=='counter_pair']
    for x in pairs:
        if list(unpack(x['raw'])) != x['counts'] or x['absolute_velocity'] is not False:
            raise ValueError('Counter word or interpretation changed')
        proof = attribution(x['field'], x['line'])
        if not proof or any(x.get(k)!=v for k,v in proof.items()):
            return False
    return bool(pairs)
