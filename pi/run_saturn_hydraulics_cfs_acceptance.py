"""Original AS-512 integrated S-IVB relays and finite LOX pressure acceptance."""
import argparse,json
from pathlib import Path
from sii_relay_acceptance import assess as assess_sii_relays
from saturn_flight_fixture import configuration
from sivb_engine_relays import estimate as relays
from sii_engine_relays import estimate as sii_relays
from sic_cutoff_protection import estimate as sic_protection
from sic_engine_cant import estimate as cant
from sii_hydraulics import estimate as hydraulics
from sic_fuel_pressure import estimate as fuel_pressure
from sivb_lox_pressure import estimate as pressure
from run_saturn_flight_cfs_acceptance import run

def main(runtime,build,output):
    c=configuration();stage=c['propulsion']['stages']['SIVB'];stage['engine_relays']=relays();stage['lox_pressure']=pressure(stage['oxidizer_kg']);c['propulsion']['stages']['SII']['engine_relays']=sii_relays();c['propulsion']['sic_cutoff_protection']=sic_protection(c['propulsion']['stages']['SIC'].get('center_engine_index',0))
    c['sic_cant']=cant(c['engines']['SIC']);stage['engine_relays']['engine_ready']=False
    c['propulsion']['stages']['SIC']['fuel_pressure']=fuel_pressure(c['propulsion']['stages']['SIC']['fuel_kg'])
    c['sii_hydraulics']=hydraulics()
    r=run(runtime,build,output,800,c);path=Path(output)/'cfs.json';checks={}
    if path.exists():
        p=json.loads(path.read_text())['plant']['propulsion'];q=p['lox_pressure']['SIVB'];cfg=q['configuration']
        addresses={e['address'] for e in q['events']}
        sii=p['engine_relays']['SII'];sii_addresses={e['address'] for e in sii['events'] if 'address' in e}
        vehicle=json.loads(path.read_text())['plant']; cant_events=vehicle['sic_cant']['events']
        fuel=p['fuel_pressure']['SIC'];fc=fuel['configuration']
        h=vehicle['sii_hydraulics'];hc=h['configuration']
        checks=dict(hydraulics_unlocked=h['unlocked'],hydraulic_work_delivered=sum(h['used_j'])>0,hydraulic_work_conserved=all(abs(h['reserve_j'][i]-(hc['capacity_j']*hc['initial_fraction']+h['input_j'][i]-h['used_j'][i]-h['lost_j'][i]))<1e-5 for i in range(5)),fuel_pressure_commands={e['address'] for e in fuel['events']}=={0o2,0o55,0o35},fuel_gas_conserved=abs(fuel['tank_gas_kg']+fuel['bottle_gas_kg']-fc['tank_gas_kg']-fc['bottle_gas_kg'])<1e-9,fuel_gas_transferred=fuel['tank_gas_kg']>fc['tank_gas_kg'],cant_switched_on_and_off=any(e['enabled'] for e in cant_events) and not vehicle['sic_cant']['enabled'],ready_bypass_accepted=any(e.get('address')==0o143 for e in p['engine_relays']['SIVB']['events']) and p['engine_relays']['SIVB']['engine_ready'],sic_selectors_observed=all(any(e.get('stage')==stage and e.get('address')==address for e in p['sic_cutoff_protection']['events']) for stage,address in (('SIC',0o142),('SIC',0o37),('IU',0o61),('IU',0o16),('IU',0o36),('IU',0o21))),sic_no_premature_shutdown=all(e['seconds']>=138.7 for e in p['sic_cutoff_protection']['events'] if 'event' in e),sii_start_ready_cutoff=assess_sii_relays(json.loads(path.read_text()))['passed'],sii_shutdown=not sii['drive'] and p['stages']['SII']['burned']>0,all_pressure_contacts=addresses=={0o152,0o172,0o171,0o167},
            no_invented_gas=abs(q['tank_gas_kg']+q['bottle_gas_kg']-cfg['initial_tank_gas_kg']-cfg['initial_bottle_gas_kg'])<1e-10,
            actual_gas_transfer=q['tank_gas_kg']>cfg['initial_tank_gas_kg'],
            finite_inventory=q['bottle_gas_kg']>=0,original_burn=p['stages']['SIVB']['burned']>0,
            relay_shutdown=not p['engine_relays']['SIVB']['drive'],
            pressure_contacts_owned=all('SIVB/'+format(a,'03o') not in p['unmodeled_selector_functions'] for a in addresses))
    r['pressure_checks']=checks;r['passed'] &= bool(checks) and all(checks.values())
    (Path(output)/'saturn-hydraulics-summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'],checks=r['pressure_checks'])));raise SystemExit(not r['passed'])
