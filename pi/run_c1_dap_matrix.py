from pathlib import Path
import json
from lm_dap_acceptance import run
if __name__=='__main__':
 rows=[]
 for stage in ('descent','ascent'):
  for axis in range(3):
   for target in (-10.,10.):
    r=run(axis,target,stage=stage);rows.append(r)
    print(stage,axis,target,r['passed'],r['tolerances'],flush=True)
 Path('validation/c1-dap-nominal-maneuvers.json').write_text(json.dumps(dict(passed=all(r['passed'] for r in rows),cases=rows),indent=2))
