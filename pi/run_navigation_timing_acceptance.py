"""Measure original V47 transfer at supported simulation scheduling intervals."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parent

def run(output):
    output=Path(output)
    output.mkdir(parents=True,exist_ok=False)
    summary=dict(passed=False,cases={},electrical_timing_validated=False,
                 full_navigation_initialization_validated=False)
    try:
        for milliseconds in (1,5,10,20):
            report=output/('v47-'+str(milliseconds)+'ms.json')
            with (output/('v47-'+str(milliseconds)+'ms.log')).open('w') as log:
                child=subprocess.run([sys.executable,str(ROOT/'v47_navigation.py'),
                    '--native','--quantum',str(milliseconds/1000),'--output',str(report)],
                    cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=900)
            if child.returncode:
                raise RuntimeError('Original transfer failed at '+str(milliseconds)+' ms')
            data=json.loads(report.read_text(encoding='utf-8'))
            transfer=data['transfer_assessment'];timing=data['delivery_timing']
            if not data['passed'] or not timing['within_quantum']:
                raise RuntimeError('Unverified navigation timing case')
            summary['cases'][str(milliseconds)]=dict(passed=True,
                procedure_sha256=data['procedure_sha256'],received=transfer['received'],
                complete_at=transfer['complete_at'],data_consumed=transfer['data_consumed'],
                delivery_timing=timing)
        cases=list(summary['cases'].values())
        if len({c['procedure_sha256'] for c in cases})!=1:
            raise RuntimeError('Different input procedures')
        # Compare the actual received words, not only each run against itself.
        if any(c['received']!=cases[0]['received'] for c in cases[1:]):
            raise RuntimeError('Receiver payload depends on simulation quantum')
        summary['passed']=True
    except Exception as error:
        summary['error']=str(error)
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    return summary

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    report=run(args.output)
    print(json.dumps(report,indent=2))
    raise SystemExit(0 if report['passed'] else 1)
