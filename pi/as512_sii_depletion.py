"""AS-512 S-II delayed depletion contact, with explicit lumped estimates.

The report has no usable point-sensor trace. This derives an equivalent mass
threshold from the reported cutoff inventory and configured low-mixture flow;
it does not claim a measured sensor height or fit a trajectory checkpoint.
"""
import copy
import hashlib
from pathlib import Path

SOURCE = 'references/AS512-flight-evaluation-NASA-TM-X-69534.pdf'
SHA256 = '8e543894efef0d9a3862ded599001d1d9c83b0e5684f85dbe85abd981f2eaa42'


def configure(configuration):
    if hashlib.sha256((Path(__file__).resolve().parent / SOURCE).read_bytes()).hexdigest() != SHA256:
        raise ValueError('AS-512 depletion source changed')
    c = copy.deepcopy(configuration)
    stage = c['propulsion']['stages']['SII']
    if 'level_cutoff' in stage:
        raise ValueError('S-II depletion already configured')
    low = stage['mixture_control']['low']
    # Four outboards remain after original center-engine cutoff. The lumped
    # tank includes below-tank inventory: do not confuse 635 kg with 1402 kg.
    flow = 4 * low['engine_flow_kg_s'] * low['mixture_ratio'] / (1 + low['mixture_ratio'])
    delay = 1.5
    residual = 635. + 767.
    threshold = residual + delay * flow
    stage['level_cutoff'] = dict(fuel_kg=None, oxidizer_kg=threshold, delay_s=delay,
        provenance='AS-512 report 6-10/6-12 and Table16-3; equivalent threshold from 1402 kg lumped cutoff LOX plus 1.5 s configured four-engine low-mode flow; point-sensor measurement unavailable')
    report = dict(source_file=SOURCE, sha256=SHA256, pdf_pages=[86, 88, 229],
        cutoff_delay_s=delay, cutoff_lox_in_tank_kg=635., cutoff_lox_below_tank_kg=767.,
        estimated_threshold_kg=threshold, assumed_lox_flow_kg_s=flow,
        estimates=['Constant low-mode four-outboard flow during delay',
                   'Lumped inventory threshold substitutes for unavailable liquid-level sensor trace',
                   'Existing finite thrust tail retained; pre-cutoff cavitation is not modeled'],
        historical_sensor_calibration_verified=False, reference_trajectory_used=False)
    c['provenance'] += '; source S-II 1.5 s depletion delay with documented equivalent mass threshold'
    return c, report
