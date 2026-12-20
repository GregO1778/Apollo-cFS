"""Export an explicit Apollo 17 accelerometer error-injection bench profile."""
import math
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent

def profile(pgns_phase, ags_phase, include_gyro=False):
    if type(include_gyro) is not bool:raise ValueError("include_gyro must be boolean")
    data = json.loads((ROOT/'references/apollo17-sensor-calibration.json').read_text())
    pdf = ROOT/'references'/data['source_file']
    if hashlib.sha256(pdf.read_bytes()).hexdigest() != data['source_sha256']:
        raise ValueError('Calibration source hash mismatch')
    pgns = data['pgns'].get(pgns_phase)
    ags = data['ags'].get(ags_phase)
    if not isinstance(pgns, dict) or 'bias_cm_s2' not in pgns:
        raise ValueError('Select a reported PGNS bias phase')
    if not isinstance(ags, dict) or ags_phase.startswith('preflight_') or ags.get('bias_micro_g') is None:
        raise ValueError('Select a reported AGS flight-load or inflight bias phase')
    config = {
        'pipa_calibration': {'bias_m_s2': [x*.01 for x in pgns['bias_cm_s2']]},
        'asa_calibration': {'bias_m_s2': [x*9.80665e-6 for x in ags['bias_micro_g']]}
    }
    if include_gyro:
        drift=ags.get('gyro_drift_deg_hr')
        if drift is None:raise ValueError('Selected phase has no reported gyro drift; no value is inferred')
        config['asa_gyro_calibration']={'bias_rad_s':[x*math.pi/(180*3600) for x in drift]}
    if 'scale_error_ppm' in pgns:
        config['pipa_calibration']['scale_error'] = [x*1e-6 for x in pgns['scale_error_ppm']]
    return config, {
        'source': data['source'], 'source_sha256': data['source_sha256'],
        'pgns_phase': pgns_phase, 'ags_phase': ags_phase,
        'purpose': 'Sensor error-injection bench; not a mission initialization',
        'gyro_drift_injected': include_gyro,
        'assumptions': [
            'Reported biases are injected as additive sensor errors with their reported signs',
            'Source X/Y/Z axes are identified with the configured sensor axes',
            'Unreported scale errors remain ideal; no interpolation between phases',
            'Flight-computer compensation loads are not modified'
        ],
        'full_mission_validated': False, 'limitations': data['limitations']
    }

def gyro_profile(phase):
    """Reported AGS gyro drift without requiring a simultaneous bias measurement."""
    data=json.loads((ROOT/'references/apollo17-sensor-calibration.json').read_text())
    raw=(ROOT/'references'/data['source_file']).read_bytes()
    if hashlib.sha256(raw).hexdigest()!=data['source_sha256']:raise ValueError('Calibration source hash mismatch')
    if phase not in ('flight_load','system_activation','post_landing','pre_lift_off','post_ascent','post_docking'):
        raise ValueError('Reported AGS flight gyro phase required')
    drift=data['ags'][phase].get('gyro_drift_deg_hr')
    if drift is None:raise ValueError('Selected phase has no reported gyro drift; no value is inferred')
    return {'bias_rad_s':[x*math.pi/(180*3600) for x in drift]},dict(source=data['source'],source_sha256=data['source_sha256'],ags_phase=phase,purpose='Original FP8 gyro error-injection and compensation qualification; not mission initialization',full_mission_validated=False,assumptions=['Source X/Y/Z identified with configured ASA gyro axes','Reported drift is additive; original compensation is left to FP8 function 6','No unreported phase or scale values inferred'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pgns-phase', required=True)
    parser.add_argument('--ags-phase', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--include-gyro',action='store_true',help='Inject the selected phase gyro drift; reject unreported values')
    args = parser.parse_args()
    try:
        config, provenance = profile(args.pgns_phase, args.ags_phase,args.include_gyro)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    args.output.write_text(json.dumps(config, indent=2)+'\n')
    evidence = args.output.with_suffix('.provenance.json')
    evidence.write_text(json.dumps(provenance, indent=2)+'\n')
    print('Wrote sensor bench configuration and provenance:', args.output, evidence)

if __name__ == '__main__':
    main()
