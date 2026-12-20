"""Original AS-512 native/cFS acceptance with explicit S-IVB engine relays."""
import argparse,json
from pathlib import Path
from saturn_flight_fixture import configuration
from sivb_engine_relays import estimate
from run_saturn_flight_cfs_acceptance import run

def main(runtime,build,output):
    c=configuration();c['propulsion']['stages']['SIVB']['engine_relays']=estimate()
    r=run(runtime,build,output,800,c);path=Path(output)/'cfs.json';checks={}
    if path.exists():
        p=json.loads(path.read_text())['plant']['propulsion'];relay=p['engine_relays']['SIVB']
        addresses={e['address'] for e in relay['events'] if 'address' in e}
        checks=dict(start_then_mainstage=all(a in addresses for a in (0o23,0o163,0o157,0o135,0o21)),
            cutoff_channels_seen=all(a in addresses for a in (0o115,0o54)),
            cutoffs_inhibit=not relay['drive'] and all(relay['actual'][n] for n in ('cutoff1','cutoff2')),
            original_thrust=p['stages']['SIVB']['burned']>0,
            physical_shutdown=p['stages']['SIVB']['engine_out_sent'],
            contacts_have_consumers=all('SIVB/'+format(a,'03o') not in p['unmodeled_selector_functions'] for a in addresses))
    r['relay_checks']=checks;r['passed'] &= bool(checks) and all(checks.values())
    (Path(output)/'relay-summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'],error=r.get('error'),relay_checks=r['relay_checks'])));raise SystemExit(not r['passed'])
