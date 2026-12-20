"""Fail-closed qualification of source records before historical comparison."""
import hashlib
import json
from pathlib import Path
from mission_reference_corpus import load, independent_ids

ROOT = Path(__file__).resolve().parent
ENTRY_REVIEW_SHA256 = '5b32f3dc61b2299e8bedee628790f8ff4f6ccb391d30fd3911b93a2a243fe955'


def entry_source_review():
    raw = (ROOT/'references/apollo17-entry-source-review.json').read_bytes()
    if hashlib.sha256(raw).hexdigest() != ENTRY_REVIEW_SHA256:
        raise ValueError('Entry source review changed without requalification')
    data = json.loads(raw)
    with (ROOT/data['source']['file']).open('rb') as f:
        actual = hashlib.file_digest(f, 'sha256').hexdigest()
    if actual != data['source']['sha256']:
        raise ValueError('Entry source PDF identity mismatch')
    return data


def state_holdout_readiness(selected_ids, used_for_initialization_or_calibration):
    """Inventory blockers, never convert absent accuracy into a zero allowance.

    This selects from the reviewed mission-report corpus, not arbitrary caller
    records. A separate source can resolve a blocker only after source review.
    """
    selected = independent_ids(selected_ids, used_for_initialization_or_calibration)
    states = {row['id']: row for row in load('state')['states']}
    unknown = set(selected) - states.keys()
    if unknown:
        raise ValueError('Unknown state reference IDs: ' + ', '.join(sorted(unknown)))
    entry = entry_source_review()
    rows = []
    for key in selected:
        source = states[key]
        blockers = []
        if key in entry['affected_corpus_ids']:
            blockers.append('Entry source provenance unresolved; published program-summary values are predictions')
        if source['measurement_uncertainty'] is None:
            blockers.append('Measurement uncertainty not quantified by this source')
        if not source['position_vector_available']:
            blockers.append('No reviewed full position and velocity vectors')
        if source['reference_body'] == 'Earth':
            blockers.append('Radial altitude versus ellipsoidal height requires explicit comparison definition')
        rows.append(dict(id=key, blockers=blockers, eligible_for_full_trajectory_comparison=not blockers))
    return dict(records=rows, ready=all(not r['blockers'] for r in rows),
                historical_agreement_passed=None,
                scope='Reference readiness only; no simulation results evaluated')
