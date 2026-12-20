"""Run and assess original navigation initialization acceptance procedures.

These are synthetic software/interface tests, not historical mission certification.
Every cFS run requires a fresh paused runtime and exclusive bridge access.
"""
import argparse,hashlib,json
from pathlib import Path

ROOT=Path(__file__).resolve().parent
MODES={'lm-alignment':'cfs-lm-star-alignment.json','cm-alignment':'cfs-cm-star-alignment.json','v47-transfer':'cfs-v47-navigation.json'}


def execute(mode, native=False):
    if mode not in MODES or type(native) is not bool:raise ValueError('Choose an initialization acceptance mode')
    if mode=='cm-alignment':
        from cm_star_alignment import procedure
    elif mode=='lm-alignment':
        from lm_star_alignment import procedure
    else:
        from v47_navigation import procedure
    raw=(ROOT/'scenarios'/MODES[mode]).read_bytes();p=json.loads(raw)
    if p!=procedure():raise ValueError('Saved procedure differs from its current generator')
    expected=None
    if mode=='v47-transfer':
        reference=json.loads((ROOT/'references/synthetic-v47-expected.json').read_text())
        if hashlib.sha256(raw).hexdigest()!=reference['procedure_sha256']:
            raise ValueError('Synthetic expected words belong to a different procedure')
        expected=reference['expected']
    if native:
        if mode=='v47-transfer':
            from v47_navigation import run_native
            result=run_native(p)
        else:
            from navigation_initialization import run_native
            result=run_native({'procedure':p})
    else:
        from cfs_procedure import run
        result=run(p,navigation=mode=='v47-transfer')
    if result['passed']:
        if mode=='v47-transfer':
            from v47_navigation import assess_transfer
            assessment=assess_transfer(result,expected)
        else:
            from lm_star_alignment import assess
            assessment=assess(result,'CM' if mode=='cm-alignment' else 'LM')
        result['acceptance_assessment']=assessment
        result['passed']=result['passed'] and assessment['passed']
    result.update(mode=mode,backend='native' if native else 'original-engine cFS',
                  procedure_file_sha256=hashlib.sha256(raw).hexdigest(),
                  full_navigation_initialization_validated=False,full_mission_validated=False)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=MODES)
    p.add_argument('--native',action='store_true');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    try:r=execute(a.mode,a.native)
    except Exception as exc:r=dict(passed=False,error=str(exc),full_navigation_initialization_validated=False)
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(r,indent=2)+'\n')
    print('PASS: synthetic initialization acceptance' if r['passed'] else 'FAIL: '+r.get('error','Acceptance comparison failed'))
    return 0 if r['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
