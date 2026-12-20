"""Visually checked AS-512 Table 5-2, not a full flight propulsion profile."""
import json,hashlib
from pathlib import Path


def load():
    root=Path(__file__).resolve().parent
    data=json.loads((root/'references/as512-f1-standard-performance.json').read_text())
    source=root/data['source_file']
    if hashlib.sha256(source.read_bytes()).hexdigest()!=data['source_sha256']:
        raise ValueError('AS-512 engine reference source identity mismatch')
    data['si_rows']=[dict(engine_number=r['engine_number'],engine_thrust_n=r['thrust_1000_lbf']*1000*4.4482216152605,
                         engine_flow_kg_s=r['total_flow_lbm_s']*.45359237,mixture_ratio=r['mixture_ratio_lox_fuel'])
                     for r in data['engine_rows']]
    return data
