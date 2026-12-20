
import json
from pathlib import Path
from lm_star_alignment import procedure as alignment
from lm_descent_entry import procedure as entry
from navigation_initialization import run_native
from original_runtime import decode_dsky
if __name__=='__main__':
 p=alignment();q=entry(False);offset=p['duration']
 p['name']='Exploratory P63 entry after synthetic P51 without mission flight loads'
 p['events'] += [{**e,'at':round(e['at']+offset,2)} for e in q['events']]
 p['duration']=round(offset+q['duration'],2)
 p['checks'].append(dict(at=p['duration'],computer='LM',path=['state','pgns_initialization','reference_matrix_valid'],equals=1))
 report=run_native({'procedure':p})
 state=report['final_computers']['LM']['state']
 report['exploratory_only']=True
 report['descent_validated']=False
 report['display']=state.get('dsky') or decode_dsky(state['relays'])
 Path('validation/p63-after-p51-probe.json').write_text(json.dumps(report,indent=2))
 print(json.dumps(dict(procedure_checks=report['passed'],display=report['display'],throttle=state.get('throttle'),error=report.get('error'))))
