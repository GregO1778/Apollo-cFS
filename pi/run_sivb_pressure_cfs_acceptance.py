"""Original AS-512 integrated S-IVB relays and finite LOX pressure acceptance."""
import argparse,json
from pathlib import Path
from saturn_flight_fixture import configuration
from sivb_engine_relays import estimate as relays
from sivb_lox_pressure import estimate as pressure
from run_saturn_flight_cfs_acceptance import run

def main(runtime,build,output):
    c=configuration();stage=c['propulsion']['stages']['SIVB'];stage['engine_relays']=relays();stage['lox_pressure']=pressure(stage['oxidizer_kg'])
    r=run(runtime,build,output,800,c);path=Path(output)/'cfs.json';checks={}
    if path.exists():
        p=json.loads(path.read_text())['plant']['propulsion'];q=p['lox_pressure']['SIVB'];cfg=q['configuration']
        addresses={e['address'] for e in q['events']}
        checks=dict(all_pressure_contacts=addresses=={0o152,0o172,0o171,0o167},
            no_invented_gas=abs(q['tank_gas_kg']+q['bottle_gas_kg']-cfg['initial_tank_gas_kg']-cfg['initial_bottle_gas_kg'])<1e-10,
            actual_gas_transfer=q['tank_gas_kg']>cfg['initial_tank_gas_kg'],
            finite_inventory=q['bottle_gas_kg']>=0,original_burn=p['stages']['SIVB']['burned']>0,
            relay_shutdown=not p['engine_relays']['SIVB']['drive'],
            pressure_contacts_owned=all('SIVB/'+format(a,'03o') not in p['unmodeled_selector_functions'] for a in addresses))
    r['pressure_checks']=checks;r['passed'] &= bool(checks) and all(checks.values())
    (Path(output)/'pressure-summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'],checks=r['pressure_checks'])));raise SystemExit(not r['passed'])
