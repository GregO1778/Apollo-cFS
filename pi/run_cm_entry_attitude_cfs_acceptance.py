"""Compare physical CM/SM separation and P63 control in native and cFS."""
import argparse
import json
from c1_cfs_powered import CfsLmComputer
from cm_entry_attitude_acceptance import run
from run_lm_reference_clock_cfs_acceptance import run as isolated


def acceptance(computer,entry_flight=False,earth_landing=False,pressure_landing=False):
    native = run(progress=lambda r: print('native', json.dumps(r), flush=True),entry_flight=entry_flight,earth_landing=earth_landing,pressure_landing=pressure_landing)
    if native.get('error'): return dict(passed=False, native=native)
    actual = run(CfsLmComputer(computer.bridge, target='CM'),
                 progress=lambda r: print('cFS', json.dumps(r), flush=True),entry_flight=entry_flight,earth_landing=earth_landing,pressure_landing=pressure_landing)
    keys = ('checks', 'samples', 'plant', 'output_frames', 'output_sha256',
            'hold_maximum', 'control_envelope', 'separation', 'released_SM')
    if entry_flight:keys=('checks','samples','plant','output_frames','output_sha256','separation','ephemeris','navigation_error_maximum','programs')
    comparisons = {k: k in native and native[k] == actual.get(k) for k in keys}
    return dict(passed=native['passed'] and actual['passed'] and all(comparisons.values()),
                native_cfs_match=all(comparisons.values()), comparisons=comparisons,
                native=native, cfs=actual, complete_entry=False, historical_flight_validated=False)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    for name in ('runtime', 'build', 'output'): p.add_argument('--'+name, required=True)
    p.add_argument('--entry-flight',action='store_true');p.add_argument('--earth-landing',action='store_true');p.add_argument('--pressure-landing',action='store_true')
    a = p.parse_args()
    result = isolated(a.runtime, a.output, lambda c:acceptance(c,a.entry_flight,a.earth_landing,a.pressure_landing), 'cm_entry_attitude', a.build, prepare=False)
    print(json.dumps(dict(passed=result['passed'], error=result.get('error'))))
    raise SystemExit(not result['passed'])
