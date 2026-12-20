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
from sivb_hydraulics import estimate as sivb_hydraulics
from sii_feed_isolation import estimate as feed_isolation
from sii_pogo import estimate as pogo
from sivb_solid_ullage import estimate as solids
from saturn_jettison import NAME as PACK
from sic_fuel_pressure import estimate as fuel_pressure
from sivb_lox_pressure import estimate as pressure
from run_saturn_flight_cfs_acceptance import run

def main(runtime,build,output):
    c=configuration();stage=c['propulsion']['stages']['SIVB'];stage['engine_relays']=relays();stage['lox_pressure']=pressure(stage['oxidizer_kg']);c['propulsion']['stages']['SII']['engine_relays']=sii_relays();c['propulsion']['sic_cutoff_protection']=sic_protection(c['propulsion']['stages']['SIC'].get('center_engine_index',0))
    c['sic_cant']=cant(c['engines']['SIC']);stage['engine_relays']['engine_ready']=False
    c['propulsion']['stages']['SIC']['fuel_pressure']=fuel_pressure(c['propulsion']['stages']['SIC']['fuel_kg'])
    c['sii_hydraulics']=hydraulics()
    c['propulsion']['ullage_jettison']=dict(mass_kg=10.,supply_v=28.,capacitance_f=.01,charge_resistance_ohm=10.,leak_resistance_ohm=1000.,minimum_fire_energy_j=1.,release_delay_s=.007,provenance='Synthetic integration fixture, not flight hardware calibration')
    c['geometry'][PACK]=dict(center_body_m=[5.,0.,0.],inertia_per_kg_m2=[[1.,0.,0.],[0.,2.,0.],[0.,0.,2.]])
    c['releases'][PACK]=dict(retained_impulse_body_ns=[0.,0.,0.],application_point_body_m=[5.,0.,0.])
    c['propulsion']['solid_ullage']=solids()
    for i,rocket in enumerate(c['propulsion']['solid_ullage']['rockets']):
        rocket.update(fuel_kg=.1,thrust_n=2.,location_body_m=[5.,0.,(-1 if i==0 else 1)*2.])
    c['propulsion']['solid_ullage']['provenance']+='; synthetic scaled acceptance substitutes 0.1 kg/2 N per rocket for tiny bench stage; no historical inference'
    c['sii_pogo']=pogo()
    c['sivb_hydraulics']=sivb_hydraulics()
    c['propulsion']['stages']['SII']['feed_isolation']=feed_isolation()
    r=run(runtime,build,output,800,c,batch_steps=True);path=Path(output)/'cfs.json';checks={}
    if path.exists():
        p=json.loads(path.read_text())['plant']['propulsion'];q=p['lox_pressure']['SIVB'];cfg=q['configuration']
        addresses={e['address'] for e in q['events']}
        sii=p['engine_relays']['SII'];sii_addresses={e['address'] for e in sii['events'] if 'address' in e}
        vehicle=json.loads(path.read_text())['plant']; cant_events=vehicle['sic_cant']['events']
        fuel=p['fuel_pressure']['SIC'];fc=fuel['configuration']
        h=vehicle['sii_hydraulics'];hc=h['configuration']
        solid=p['solid_ullage']
        pg=vehicle['sii_pogo'];pc=pg['configuration']
        feed=p['feed_isolation']['SII']
        sh=vehicle['sivb_hydraulics'];shc=sh['configuration']
        checks=dict(sivb_aux_off_delivered=any(e['address']==0o74 for e in sh['events']) and not sh['flight_mode'],sivb_aux_electrical_balance=abs(sh['battery_j']+sh['electrical_used_j']-shc['battery_j'])<1e-6,sivb_hydraulic_balance=abs(sh['reserve_j']-(shc['capacity_j']*shc['initial_fraction']+sh['input_j']-sh['used_j']-sh['lost_j']))<1e-5,sivb_hydraulic_work=sh['used_j']>0,feed_contacts_observed={e['address'] for e in feed['events'] if 'address' in e}=={0o54,0o134,0o75,0o55,0o122,0o126},feed_closed_after_cutoff=all(all(v) for v in feed['closed']),feed_no_nominal_limiter_trip=not any(feed['tripped']),pogo_contacts_observed={e['address'] for e in pg['events'] if 'address' in e}=={0o5,0o135,0o152,0o146,0o166},pogo_no_nominal_cutoff=not pg['cutoff'],pogo_gas_conserved=abs(pg['gas_kg']+pg['bottle_gas_kg']+pg['leaked_gas_retained_kg']-pc['initial_gas_kg']-pc['bottle_gas_kg'])<1e-9,solid_charge_fire_observed={e['address'] for e in solid['events']}=={0o164,0o124},solid_finite_burn=all(abs(x['burned']-.1)<1e-10 and abs(x['impulse']-2*3.87)<1e-8 for x in solid['rockets']),solid_jettison=p['ullage_jettison']['released'] and any(b['name']==PACK for b in vehicle['released_bodies']),hydraulics_unlocked=h['unlocked'],hydraulic_work_delivered=sum(h['used_j'])>0,hydraulic_work_conserved=all(abs(h['reserve_j'][i]-(hc['capacity_j']*hc['initial_fraction']+h['input_j'][i]-h['used_j'][i]-h['lost_j'][i]))<1e-5 for i in range(5)),fuel_pressure_commands={e['address'] for e in fuel['events']}=={0o2,0o55,0o35},fuel_gas_conserved=abs(fuel['tank_gas_kg']+fuel['bottle_gas_kg']-fc['tank_gas_kg']-fc['bottle_gas_kg'])<1e-9,fuel_gas_transferred=fuel['tank_gas_kg']>fc['tank_gas_kg'],cant_switched_on_and_off=any(e['enabled'] for e in cant_events) and not vehicle['sic_cant']['enabled'],ready_bypass_accepted=any(e.get('address')==0o143 for e in p['engine_relays']['SIVB']['events']) and p['engine_relays']['SIVB']['engine_ready'],sic_selectors_observed=all(any(e.get('stage')==stage and e.get('address')==address for e in p['sic_cutoff_protection']['events']) for stage,address in (('SIC',0o142),('SIC',0o37),('IU',0o61),('IU',0o16),('IU',0o36),('IU',0o21))),sic_no_premature_shutdown=all(e['seconds']>=138.7 for e in p['sic_cutoff_protection']['events'] if 'event' in e),sii_start_ready_cutoff=assess_sii_relays(json.loads(path.read_text()))['passed'],sii_shutdown=not sii['drive'] and p['stages']['SII']['burned']>0,all_pressure_contacts=addresses=={0o152,0o172,0o171,0o167},
            no_invented_gas=abs(q['tank_gas_kg']+q['bottle_gas_kg']-cfg['initial_tank_gas_kg']-cfg['initial_bottle_gas_kg'])<1e-10,
            actual_gas_transfer=q['tank_gas_kg']>cfg['initial_tank_gas_kg'],
            finite_inventory=q['bottle_gas_kg']>=0,original_burn=p['stages']['SIVB']['burned']>0,
            relay_shutdown=not p['engine_relays']['SIVB']['drive'],
            pressure_contacts_owned=all('SIVB/'+format(a,'03o') not in p['unmodeled_selector_functions'] for a in addresses))
    r['pressure_checks']=checks;r['passed'] &= bool(checks) and all(checks.values())
    (Path(output)/'saturn-hydraulic-summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'],checks=r['pressure_checks'])));raise SystemExit(not r['passed'])
