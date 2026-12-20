"""Read the original LE50 operands after a bounded negative diagnostic.

This does not modify a flight word, supply a trajectory or repair the halt.
The retained library handle permits read-only inspection of the same engine
instance used by the existing native test.
"""
import argparse
import ctypes
import json
from pathlib import Path

from original_runtime import library_path
from original.telemetry import signed_word
from saturn_mission_reference import clock
from saturn_navigation_acceptance import native


def diagnose(preflight_gmt_seconds):
    lib = ctypes.CDLL(str(library_path('lvdc')))
    lib.cpu_memory.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.cpu_memory.restype = ctypes.c_int
    result = native(10000, preflight_gmt_seconds=preflight_gmt_seconds, expected_halt=True)
    # Original listing: D.VZDS 2/17 data 012, B14; L.E50's 500B14
    # literal is 2/15 data 313. The CPU stores the 26-bit runtime word.
    velocity_word = lib.cpu_memory(2*48+0o17*3+2, 0o12)
    threshold_word = lib.cpu_memory(2*48+0o15*3+2, 0o313)
    velocity = signed_word(velocity_word)*2.**(14-25)
    threshold = signed_word(threshold_word)*2.**(14-25)
    if threshold != 500.:
        raise ValueError('Archived LE50 threshold/address differs; source review required')
    if not velocity < threshold or not result['negative_test_passed']:
        raise ValueError('Halt operands do not agree with the original TMI test')
    latest = next(r for r in result['state']['telemetry'] if r['name']=='D.VZDS')
    return dict(workstream='SF-1', defect='SF-1-H', defect_resolved=False,
                diagnostic_passed=True, flight_execution_passed=False,
                preflight_gmt_seconds=preflight_gmt_seconds,
                mission_preflight_gmt_seconds=clock()['preflight_gmt_seconds'],
                simulation_seconds=result['plant']['seconds'], cycles=result['cycles'],
                velocity_word=velocity_word, threshold_word=threshold_word,
                downrange_velocity_m_s=velocity, required_downrange_velocity_m_s=threshold,
                velocity_deficit_m_s=threshold-velocity, latest_telemetry=latest,
                clamp=result['plant']['ladder'], profile=result['profile'],
                limitations=['Synthetic vehicle and instrument configuration retained',
                             'Exact halt operands explain the branch, not the complete physical root cause',
                             'No threshold, program instruction or sensor value was patched'])


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mission-clock',action='store_true')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    report=diagnose(clock()['preflight_gmt_seconds'] if args.mission_clock else 20000.)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('latest_telemetry','clamp','profile')},indent=2))
