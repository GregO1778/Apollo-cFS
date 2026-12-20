"""Sensitivity study for the explicitly estimated upright water-contact model.

The sampled envelope is an engineering assumption, not a confidence interval
or flight qualification. No trajectory or acceptance tolerance is fitted.
"""
import copy
import hashlib
import itertools
import json
import math
from pathlib import Path
from cm_water_response import WaterResponse, estimated_configuration


def default_envelope():
    return {
        'water_density_kg_m3': [1000., 1025.],
        'waterplane_area_m2': [8., 12.],
        'vertical_drag_coefficient': [.7, 1.3],
        'effective_height_m': [1.5, 2.5],
    }


def simulate(contact, config, duration=10., step=.02, integration_step=.00025):
    if not math.isfinite(duration) or duration <= 0 or duration > 120:
        raise ValueError('Study duration must be within (0,120] seconds')
    if not math.isfinite(step) or not 0 < step <= .02:
        raise ValueError('Study step must be within (0,0.02] seconds')
    model = WaterResponse(contact, config)
    count = math.ceil(duration / step)
    for _ in range(count):
        model.advance(duration / count, integration_step=integration_step)
    return model.snapshot()


def assess(contact, envelope=None, duration=10.):
    envelope = default_envelope() if envelope is None else copy.deepcopy(envelope)
    required = set(default_envelope())
    if not isinstance(envelope, dict) or set(envelope) != required:
        raise ValueError('Complete four-parameter sensitivity envelope required')
    for values in envelope.values():
        if (not isinstance(values, (list, tuple)) or len(values) != 2 or
            any(type(x) not in (int, float) or not math.isfinite(x) or x <= 0 for x in values)
            or values[0] >= values[1]):
            raise ValueError('Each envelope requires two increasing positive finite limits')
    cases = []
    for values in itertools.product(*(envelope[k] for k in sorted(envelope))):
        config = estimated_configuration()
        config.update(zip(sorted(envelope), values))
        config['provenance'] += '; declared sensitivity corner, not calibrated uncertainty'
        try:
            result = simulate(contact, config, duration)
            checks = {
                'energy_conserved_with_dissipation': abs(result['energy_balance_residual_j']) < .01,
                'nonnegative_dissipation': result['dissipated_energy_j'] >= 0,
                'depth_within_envelope': result['peak_depth_m'] < config['max_depth_m'],
                'contact_preserved': result['preimpact_contact'] == contact,
            }
            cases.append(dict(configuration=config, result=result, checks=checks, passed=all(checks.values())))
        except ValueError as exc:
            cases.append(dict(configuration=config, passed=False, error=str(exc)))
    nominal = estimated_configuration()
    coarse = simulate(contact, nominal, duration, .02)
    refined = simulate(contact, nominal, duration, .01, integration_step=.000125)
    errors = {key: abs(coarse[key] - refined[key]) for key in (
        'height_relative_surface_m', 'vertical_velocity_m_s', 'dissipated_energy_j')}
    tolerances = dict(height_relative_surface_m=1e-6, vertical_velocity_m_s=1e-6, dissipated_energy_j=.001)
    convergence = all(value < tolerances[key] for key, value in errors.items())
    metrics = ('peak_depth_m', 'peak_modeled_support_acceleration_m_s2', 'equilibrium_draft_m')
    bounds = {key: {'minimum': min(c['result'][key] for c in cases if 'result' in c),
                    'maximum': max(c['result'][key] for c in cases if 'result' in c)}
              for key in metrics} if any('result' in c for c in cases) else {}
    return dict(passed=all(c['passed'] for c in cases) and convergence,
        scope='Sampled sensitivity of upright calm-water estimate; not a confidence interval',
        envelope=envelope, duration_seconds=duration, cases=cases, sampled_bounds=bounds,
        step_refinement_errors=errors, step_refinement_tolerances=tolerances,
        integration_steps_seconds=[.00025,.000125], step_refinement_passed=convergence,
        historical_validation=False, six_axis_water_qualification=False, category_c_complete=False)


def from_evidence(source, duration=10.):
    raw = Path(source).read_bytes(); evidence = json.loads(raw)
    pair = evidence.get('cm_entry_attitude', {})
    if evidence.get('passed') is not True or evidence.get('runtime_unchanged') is not True or pair.get('native_cfs_match') is not True:
        raise ValueError('Passing unchanged-runtime native/cFS entry evidence required')
    native = pair['native']['plant']['earth_landing']['impact']
    cfs = pair['cfs']['plant']['earth_landing']['impact']
    if native != cfs:
        raise ValueError('Contact records differ despite equality flag')
    result = assess(cfs, duration=duration)
    result['input_sha256'] = hashlib.sha256(raw).hexdigest()
    result['contact'] = copy.deepcopy(cfs)
    result['model_sha256'] = {name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                              for name in ('cm_water_response.py', 'cm_water_sensitivity.py')}
    return result


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument('--source', required=True); p.add_argument('--output', required=True)
    p.add_argument('--duration', type=float, default=10.)
    a = p.parse_args(); result = from_evidence(a.source, a.duration)
    Path(a.output).write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({k:result[k] for k in ('passed','sampled_bounds','step_refinement_errors')}))
    raise SystemExit(not result['passed'])
