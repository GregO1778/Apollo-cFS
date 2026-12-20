"""Phase-complete six-component trajectory comparison in PACSS10.

This compares an independently produced trajectory; it never drives a plant.
Passing supplied comparison limits does not certify physical flight calibration.
Reference transcription, budgets and independence still require review.
"""
import argparse
from bisect import bisect_left
import hashlib
import json
import math
from pathlib import Path

from saturn_mission_reference import frames, mission
from saturn_reference_frames import finite
from reference_frames import vector

PHASES = {
    'ascent': (-16.96, 712.65),
    'parking_orbit': (712.65, 10978.6),
    'restart_and_injection': (10978.6, 11917.64),
    'post_injection': (11917.64, 13347.6),
}


def positive(value, label):
    value = finite(value, label)
    if value <= 0:
        raise ValueError('Positive ' + label + ' required')
    return value


def text(value, label):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('Explicit ' + label + ' required')


def series(data, expected_frame, label):
    if not isinstance(data, dict):
        raise ValueError(label + ' trajectory object required')
    expected = dict(schema_version=1, frame=expected_frame, reference_point='IU',
                    range_time_zero_utc=mission()['range_time_zero_utc'],
                    grr_range_seconds=-16.96)
    for key, value in expected.items():
        if data.get(key) != value:
            raise ValueError(label + ': incompatible ' + key)
    text(data.get('provenance'), label + ' provenance')
    rows = data.get('samples')
    if not isinstance(rows, list) or len(rows) < 2:
        raise ValueError(label + ': at least two samples required')
    result = []
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError(label + ': sample object required')
        t = finite(row.get('range_seconds'), label + ' time')
        if result and t <= result[-1]['range_seconds']:
            raise ValueError(label + ': strictly increasing times required')
        result.append(dict(range_seconds=t,
                           position_m=vector(row.get('position_m'), 3, label + ' position'),
                           velocity_m_s=vector(row.get('velocity_m_s'), 3, label + ' velocity')))
    return result


def coverage(rows, start, end, gap):
    """Require observations throughout the phase, not just its endpoints."""
    times = [r['range_seconds'] for r in rows]
    missing = []
    if times[0] > start or times[-1] < end:
        missing.append('phase endpoints not bracketed')
    gaps = [(a, b) for a, b in zip(times, times[1:])
            if b > start and a < end and b-a > gap]
    if gaps:
        missing.append('sampling gaps exceed limit')
    count = sum(start <= t <= end for t in times)
    if count < 2:
        missing.append('fewer than two samples within phase')
    return dict(passed=not missing, problems=missing, excessive_gaps=gaps,
                samples_in_phase=count)


def interpolate(rows, times, t, max_gap):
    i = bisect_left(times, t)
    if i < len(rows) and times[i] == t:
        return rows[i]
    if i == 0 or i == len(rows):
        raise ValueError('No extrapolation outside recorded trajectory')
    left, right = rows[i-1], rows[i]
    dt = times[i]-times[i-1]
    if dt > max_gap:
        raise ValueError('No interpolation across a recording gap')
    fraction = (t-times[i-1])/dt
    return {key: [a+fraction*(b-a) for a, b in zip(left[key], right[key])]
            for key in ('position_m', 'velocity_m_s')}


def compare(run, reference, budget):
    actual = series(run, 'PACSS13', 'run')
    expected = series(reference, 'PACSS10', 'reference')
    # These are declarations for review, not a claim that metadata proves independence.
    if run.get('reference_used_as_forcing') is not False:
        raise ValueError('Reference-forced/replayed trajectories cannot qualify')
    if run.get('execution_complete') is not True or run.get('faults') != []:
        raise ValueError('Faulted or unfinished execution cannot qualify')
    for label in ('source_sha256', 'transcription_provenance'):
        text(reference.get(label), 'reference ' + label)
    digest = reference['source_sha256']
    if len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest):
        raise ValueError('Reference SHA256 required')
    if not isinstance(budget, dict) or set(budget) != {'provenance', 'phases'}:
        raise ValueError('Explicit phase comparison budgets required')
    text(budget['provenance'], 'budget provenance')
    if not isinstance(budget['phases'], dict) or set(budget['phases']) != set(PHASES):
        raise ValueError('All four mission phases require budgets')
    transform = frames()
    times = [r['range_seconds'] for r in actual]
    reference_times = [r['range_seconds'] for r in expected]
    phases = {}
    for name, (start, end) in PHASES.items():
        b = budget['phases'][name]
        keys = {'maximum_run_gap_s', 'maximum_reference_gap_s',
                'position_limit_m', 'velocity_limit_m_s'}
        if not isinstance(b, dict) or set(b) != keys:
            raise ValueError('Complete limits required: ' + name)
        run_gap = positive(b['maximum_run_gap_s'], 'run gap')
        ref_gap = positive(b['maximum_reference_gap_s'], 'reference gap')
        limits = {}
        for key in ('position_limit_m', 'velocity_limit_m_s'):
            limits[key] = vector(b[key], 3, key)
            for v in limits[key]:
                positive(v, key)
        covers = dict(run=coverage(actual, start, end, run_gap),
                      reference=coverage(expected, start, end, ref_gap))
        comparisons = []
        # Include recorded run samples and exact phase boundaries: checking only
        # reference timestamps can hide excursions between historical samples.
        comparison_times = sorted({start, end} | {t for t in times + reference_times
                                                  if start <= t <= end})
        for t in comparison_times:
            try:
                ref = interpolate(expected, reference_times, t, ref_gap)
                sample = interpolate(actual, times, t, run_gap)
            except ValueError as error:
                comparisons.append(dict(range_seconds=t, passed=False, error=str(error)))
                continue
            # Transform interpolated inertial position and velocity together;
            # the Earth-rotation transport velocity cannot be omitted.
            sample = transform.to_launch_site(t, sample['position_m'], sample['velocity_m_s'], [0., 0., 0.])
            residuals = {key: [a-b for a, b in zip(sample[key], ref[key])]
                         for key in ('position_m', 'velocity_m_s')}
            passed = all(abs(v) <= limit for key, lk in
                         [('position_m', 'position_limit_m'), ('velocity_m_s', 'velocity_limit_m_s')]
                         for v, limit in zip(residuals[key], limits[lk]))
            comparisons.append(dict(range_seconds=t, passed=passed, residuals=residuals))
        statistics = {}
        valid = [r for r in comparisons if 'residuals' in r]
        if valid:
            for key in ('position_m', 'velocity_m_s'):
                statistics[key] = dict(
                    maximum_absolute=[max(abs(r['residuals'][key][i]) for r in valid) for i in range(3)],
                    rms=[math.hypot(*(r['residuals'][key][i] for r in valid))/math.sqrt(len(valid)) for i in range(3)])
        phases[name] = dict(passed=all(v['passed'] for v in covers.values())
                           and bool(comparisons) and all(r['passed'] for r in comparisons),
                           coverage=covers, comparisons=comparisons, statistics=statistics)
    return dict(trajectory_comparison_passed=all(p['passed'] for p in phases.values()),
                phases=phases, budget=budget, reference_source_sha256=digest,
                run_provenance=run['provenance'], reference_provenance=reference['provenance'],
                full_flight_validated=False, flight_calibration_verified=False,
                limitations=['Numerical comparison at both sample grids and phase boundaries with bounded linear interpolation',
                             'Supplied limits must include reconstruction, transcription, interpolation and model uncertainties',
                             'Metadata does not prove independent reference derivation or physical calibration'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run', 'reference', 'budget', 'source', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    reference = json.loads(args.reference.read_text())
    try:
        if hashlib.sha256(args.source.read_bytes()).hexdigest() != reference['source_sha256']:
            raise ValueError('Reference source identity mismatch')
        result = compare(json.loads(args.run.read_text()), reference, json.loads(args.budget.read_text()))
    except (ValueError, KeyError, TypeError) as error:
        result = dict(trajectory_comparison_passed=False, error=str(error), full_flight_validated=False)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    raise SystemExit(not result['trajectory_comparison_passed'])
