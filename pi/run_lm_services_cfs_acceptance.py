"""Original Luminary/cFS EPS transfer and pressurization fault matrix."""
import argparse,json
from pathlib import Path
from lm_flight_services import estimate
from run_lm_ces_staging_cfs_acceptance import run

def main(runtime,build,output):
    root=Path(output);root.mkdir(parents=True,exist_ok=False);results={}
    for name in ('nominal','transfer-failed','ascent-unpowered','pressurization-failed'):
        config=json.loads(Path('scenarios/retained-ascent-bench.json').read_text())
        config['descent_engine']['response_s']=0.
        config['staging_sequence']=json.loads(Path('scenarios/lm-timed-staging-bench.json').read_text())['staging_sequence']
        config['ces_sequence']=dict(powered=True,abort_delay_s=.04,provenance='Estimated bench CES timing')
        config['flight_services']=estimate();services=config['flight_services']
        services['transfer_failed']=name=='transfer-failed'
        services['supplies']['ascent']['powered']=name!='ascent-unpowered'
        services['pressurization']['failed']=name=='pressurization-failed'
        release=name in ('nominal','pressurization-failed')
        result=run(runtime,build,root/name,config=config,expected_release=.07 if release else None,expected_fire=release)
        if (root/name/'cfs.json').exists():
            actual=json.loads((root/name/'cfs.json').read_text());v=actual['vehicle'];s=v['flight_services']
            checks=dict(supply_connected=s['transferred']==release,deadface=s['descent_disconnected']==release,
                guidance_power=s['guidance_power_available'],clock=abs(s['seconds']-.1)<1e-10,
                pressure=s['aps_pressurized']==(name not in ('pressurization-failed','ascent-unpowered')),
                finite_gas=abs(s['helium_storage_kg']+s['helium_tanks_kg']+s['helium_internal_leak_kg']-2.)<1e-12)
            if release:
                times={e['event']:e['seconds'] for e in s['events']}
                checks['power_before_deadface']=times['ascent_supply_connected']<times['descent_supply_disconnected']
            result['services_checks']=checks;result['passed'] &= all(checks.values())
        results[name]=result
    report=dict(passed=all(r['passed'] for r in results.values()),cases=results,flight_calibrated=False)
    (root/'summary.json').write_text(json.dumps(report,indent=2)+'\n');return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('runtime','build','output'):p.add_argument('--'+name,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(r,indent=2));raise SystemExit(not r['passed'])
