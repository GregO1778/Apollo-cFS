"""Reviewed source reconstruction uncertainties; not simulation acceptance limits."""
import copy
import hashlib
import json
from pathlib import Path
from saturn_reference_frames import finite

ROOT = Path(__file__).resolve().parent
CATALOG_SHA256 = 'e1fb73cc141ee9932c021beb9a204430a9363b7995abbb9cc24d7fce113a74a8'


def load():
    raw = (ROOT/'references/as512-trajectory-uncertainties.json').read_bytes()
    if hashlib.sha256(raw).hexdigest() != CATALOG_SHA256:
        raise ValueError('Uncertainty catalog changed without source review')
    data = json.loads(raw)
    if hashlib.sha256((ROOT/data['source_file']).read_bytes()).hexdigest() != data['source_sha256']:
        raise ValueError('Uncertainty source identity mismatch')
    return data


def at(range_seconds):
    t = finite(range_seconds, 'range time')
    data = load()
    records = [r for r in data['records'] if r['start_s'] <= t <= r['end_s']]
    if len(records) != 1:
        raise ValueError('No reviewed uncertainty envelope at this epoch; do not interpolate source bounds')
    return dict(record=copy.deepcopy(records[0]), frame=data['component_frame'],
                source_sha256=data['source_sha256'], pdf_page=data['pdf_page'],
                simulation_acceptance_budget=False, limitations=data['limitations'])
