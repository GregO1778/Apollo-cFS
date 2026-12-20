"""Independent, fail-closed audit of bounded original CM transfer evidence.

This audits recorded execution, not Apollo historical agreement or docking.
It recomputes arrival geometry and residuals instead of trusting pass labels.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path


def assess(run):
    failures = []
    def require(condition, reason):
        if not condition:
            failures.append(reason)
    try:
        if not isinstance(run, dict):
            raise ValueError('Run must be an object')
        require(run.get('passed') is True and not run.get('error'), 'Execution did not pass')
        require(bool(run['checks']) and all(v is True for v in run['checks'].values()), 'Execution checks failed')
        end = run['intercept']; plant = run['plant']; mid = run['midcourse']
        distance = math.dist(end['vehicle_position_m'], end['target']['position_m'])
        speed = math.dist(end['vehicle_velocity_m_s'], end['target']['velocity_m_s'])
        require(math.isfinite(distance) and distance < 1000., 'Arrival outside unchanged 1 km neighborhood')
        require(math.isclose(distance, end['miss_distance_m'], abs_tol=1e-7), 'Recorded miss disagrees with geometry')
        require(math.isfinite(speed) and math.isclose(speed, end['relative_speed_m_s'], abs_tol=1e-7), 'Recorded relative speed disagrees with vectors')
        require(distance < .1 * end['no_maneuver_miss_distance_m'], 'Transfer does not improve unforced arrival by 90 percent')
        require(plant['position_m'] == end['vehicle_position_m'] and plant['velocity_m_s'] == end['vehicle_velocity_m_s'], 'Endpoint differs from physical vehicle')
        require(abs(plant['seconds'] - end['seconds']) < 1e-7 and not plant['fault'], 'Endpoint clock or physical fault')
        require(plant['sps']['command'] is False, 'SPS still commanded at arrival')
        require(min(plant['sps']['fuel_kg'], plant['sps']['oxidizer_kg']) > 100., 'SPS reserves missing')
        transitions = run['transitions']
        require([x['engine_on'] for x in transitions] == [True, False], 'Expected one original SPS start and cutoff')
        require(transitions[0]['seconds'] < transitions[1]['seconds'] < mid['epoch_physical_s'] < end['seconds'], 'Burn/update/arrival chronology invalid')
        require(mid['execution']['passed'] is True and math.hypot(*mid['execution']['residual_m_s']) < 1., 'P41 correction residual failed')
        rows = mid['execution']['rows']
        require(len(rows) >= 3 and all(x['channel31'] == 0o37777 and x['pulse_s'] == 0 for x in rows[-3:]), 'Correction lacks three neutral settling readings')
        require(all(x['passed'] is True and x['actual'] == x['expected'] and x['update_request_cleared'] is True for x in (mid['csm_update'], mid['target_update'])) and mid['lead_load']['committed'] is True and mid['lead_load']['passed'] is True, 'Original midcourse navigation loads incomplete')
        names = [s['name'] for s in run['samples']]
        required = ['P51', 'P34_complete', 'residual_trim_40', 'P00_handoff', 'ready_35_16_45', 'ready_35_06_81', 'P35_complete', 'ready_41_16_85', 'residual_trim_41']
        cursor = 0
        for name in required:
            cursor = names.index(name, cursor) + 1
        require(all(a['seconds'] <= b['seconds'] for a, b in zip(run['samples'], run['samples'][1:])), 'Sample clocks are not monotonic')
        require(run['output_frames'] > 0 and len(run['output_sha256']) == 64 and bool(run['source_sha256']), 'Source/output evidence missing')
        require(run['historical_flight_validated'] is False and run['complete_csm_modeled'] is False, 'Evidence overstates qualification')
    except (KeyError, TypeError, ValueError, IndexError, OverflowError) as error:
        failures.append('Incomplete or invalid evidence: ' + str(error))
    return dict(passed=not failures, failures=failures,
                scope='Original P34/P40/P35/P41 synthetic orbital transfer and correction',
                complete_rendezvous=False, historical_validation=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('input', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    content = args.input.read_bytes()
    result = assess(json.loads(content))
    result.update(input=str(args.input), input_sha256=hashlib.sha256(content).hexdigest())
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(result))
    raise SystemExit(not result['passed'])
