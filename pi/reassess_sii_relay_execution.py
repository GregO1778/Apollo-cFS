import argparse,hashlib,json
from pathlib import Path
from sii_relay_acceptance import assess

def reassess(directory,summary,output):
    root=Path(directory);paths=[root/'summary.json',root/summary,root/'native.json',root/'cfs.json']
    base,old,native,cfs=[json.loads(p.read_text()) for p in paths]
    assessments={n:assess(e) for n,e in [('native',native),('cfs',cfs)]}
    old_checks=old['pressure_checks'];other={k:v for k,v in old_checks.items() if k!='sii_start_ready_cutoff'}
    checks=dict(original_execution_passed=base['passed'] and all(base['checks'].values()) and base['sources_unchanged'],other_physical_checks=bool(other) and all(other.values()),correct_normal_relay_trace=all(a['passed'] for a in assessments.values()))
    result=dict(passed=all(checks.values()),checks=checks,relay_assessments=assessments,preserved_original_summary_passed=old['passed'],evidence_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},reason='Original nominal TB4 never emits SII/104; source places it in alternate TB4A. Reassessment preserves execution and failed original expectation.',new_execution=False,package2_complete=False)
    with Path(output).open('x') as f:f.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ('passed','checks')}));return result
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--directory',required=True);p.add_argument('--summary',required=True);p.add_argument('--output',required=True);a=p.parse_args();raise SystemExit(not reassess(a.directory,a.summary,a.output)['passed'])
