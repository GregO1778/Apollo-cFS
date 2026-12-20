"""Synthetic original P51 acceptance using two ideal configurable sight lines.

The flight program computes its own REFSMMAT and validity flag. This is an
optical-input/software test, not calibrated COAS/AOT or physical IMU alignment.
"""
import argparse
import json
import math
from pathlib import Path
from agc_state_units import decode_arithmetic
from p27_inputs import KEYS
from reference_frames import quaternion, inverse, rotate
from navigation_initialization import run_native
from procedure_schedule import validate

ROOT=Path(__file__).resolve().parent
# Luminary210 CONTROLLED_CONSTANTS.agc, printed page 53. Catalog coordinates
# are used as synthetic observed vectors with zero CDU angles. Real telescope
# mounting, spacecraft maneuvers and observation noise are deliberately absent.
STARS=((1,(.8747608555,.0264803244,.4838307948)),
       (3,(.4773424940,.1168141178,.8709182540)))


def procedure(body_to_inertial=None):
    attitude=quaternion([1,0,0,0] if body_to_inertial is None else body_to_inertial)
    events=[];checks=[];now=100
    def event(channel,value):
        events.append(dict(at=now/50,computer='LM',action='input',address=channel,value=value))
    def wait(ticks):
        nonlocal now
        now+=ticks
    def check_flag(value):
        checks.append(dict(at=now/50,computer='LM',path=['state','pgns_initialization','reference_matrix_valid'],equals=value))
    def keys(text):
        for key in text:
            event(0o32 if key=='P' else 0o15,0o57777 if key=='P' else KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(key,key)])
            wait(10);event(0o32 if key=='P' else 0o15,0o77777 if key=='P' else 0);wait(5)
        wait(150)
    check_flag(0)
    event(0o30,0o37777 & ~0o20400) # Turn-on and operate contacts, active low.
    wait(5500) # Original 90 s warm-up and 10.24 s CDU sequence, with margin.
    check_flag(0)
    keys('RV37E51E');keys('P')
    for number,catalog_star in STARS:
        star=rotate(inverse(attitude),catalog_star)
        az=round(math.degrees(math.atan2(star[1],star[2]))*100)
        el=round(math.degrees(math.asin(star[0]))*100)
        keys(f'V21N71E{0o700+number:05o}E');keys('P')
        keys(f'V24N87E{az:+06d}E{el:+06d}E');keys('P')
        for value in (4,8):
            event(0o16,value);wait(25);event(0o16,0);wait(5)
        keys('P');wait(500);check_flag(0)
    # Original R54 displays the star-angle discrepancy for astronaut acceptance.
    keys('P');check_flag(1)
    keys('V37E00E');check_flag(1)
    result=dict(name='Synthetic Luminary P51 two-sight-line alignment acceptance',
                duration=now/50,events=events,checks=checks)
    validate(result)
    return result


def assess(report, computer="LM", body_to_inertial=None):
    words=report['final_computers'][computer]['state']['pgns_initialization']['reference_matrix']
    matrix=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
    attitude=quaternion([1,0,0,0] if body_to_inertial is None else body_to_inertial)
    columns=[rotate(inverse(attitude),v) for v in ([1,0,0],[0,1,0],[0,0,1])]
    expected=[[columns[j][i] for j in range(3)] for i in range(3)]
    error=max(abs(matrix[i][j]-expected[i][j]) for i in range(3) for j in range(3))
    orthogonal=max(abs(sum(matrix[i][k]*matrix[j][k] for k in range(3))-(i==j)) for i in range(3) for j in range(3))
    return dict(matrix=matrix,expected_matrix=expected,max_identity_error=max(abs(matrix[i][j]-(i==j)) for i in range(3) for j in range(3)),max_reference_error=error,max_orthogonality_error=orthogonal,
                passed=report['passed'] and error<.001 and orthogonal<1e-6,
                physical_alignment_validated=False,full_navigation_initialization_validated=False,
                scope='Original P51 from synthetic catalog-consistent sight lines; no REFSMMAT or flag writes')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'scenarios/cfs-lm-star-alignment.json')
    parser.add_argument('--native',action='store_true');args=parser.parse_args()
    p=procedure();args.output.write_text(json.dumps(p,indent=2)+'\n')
    if args.native:
        r=run_native({'procedure':p});r['alignment_assessment']=assess(r) if r['passed'] else {'passed':False}
        r['passed']=r['passed'] and r['alignment_assessment']['passed']
        args.output.with_suffix('.native.json').write_text(json.dumps(r,indent=2)+'\n')
        print('PASS' if r['passed'] else json.dumps(r));return 0 if r['passed'] else 1
    return 0

if __name__=='__main__':raise SystemExit(main())

