"""Original AS-512 integrated S-IVB relays and finite LOX pressure acceptance."""
import argparse,json
from pathlib import Path
from saturn_downlink import estimate as downlink
from saturn_stage_downlinks import estimate as stage_downlinks
from cm_saturn_panel import estimate as panel
from sivb_services import estimate as services
from sii_control_routing import estimate as control_routing
from sii_tank_feed import estimate as tank_feed
from saturn_qball import estimate as qball
from saturn_eds_rates import estimate as eds_rates
from sii_relay_acceptance import assess as assess_sii_relays
from saturn_flight_fixture import configuration
from sivb_engine_relays import estimate as relays
from sii_engine_relays import estimate as sii_relays
from sic_cutoff_protection import estimate as sic_protection
from sic_engine_cant import estimate as cant
from sii_hydraulics import estimate as hydraulics
from saturn_telemetry_calibration import estimate as calibration
from saturn_spacecraft_indications import estimate as indications
from iu_cooling import estimate as cooling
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
    stage['services']=services()
    c['sii_hydraulics']=hydraulics();c['sii_control_routing']=control_routing()
    c['propulsion']['ullage_jettison']=dict(mass_kg=10.,supply_v=28.,capacitance_f=.01,charge_resistance_ohm=10.,leak_resistance_ohm=1000.,minimum_fire_energy_j=1.,release_delay_s=.007,provenance='Synthetic integration fixture, not flight hardware calibration')
    c['geometry'][PACK]=dict(center_body_m=[5.,0.,0.],inertia_per_kg_m2=[[1.,0.,0.],[0.,2.,0.],[0.,0.,2.]])
    c['releases'][PACK]=dict(retained_impulse_body_ns=[0.,0.,0.],application_point_body_m=[5.,0.,0.])
    c['propulsion']['solid_ullage']=solids()
    for i,rocket in enumerate(c['propulsion']['solid_ullage']['rockets']):
        rocket.update(fuel_kg=.1,thrust_n=2.,location_body_m=[5.,0.,(-1 if i==0 else 1)*2.])
    c['propulsion']['solid_ullage']['provenance']+='; synthetic scaled acceptance substitutes 0.1 kg/2 N per rocket for tiny bench stage; no historical inference'
    c['sii_pogo']=pogo()
    c['sivb_hydraulics']=sivb_hydraulics()
    c['eds_rates']=eds_rates();c['qball']=qball()
    c['atmosphere']=dict(radius_m=c['radius_m'],angular_velocity_inertial_rad_s=[0.,0.,0.],profile=[dict(altitude_m=h,density_kg_m3=.01,wind_inertial_m_s=[0.,0.,0.]) for h in (0.,2e6)],stages={s:dict(drag_area_m2=0.,center_body_m=[0.,0.,0.]) for s in ('SIC','SII','SIVB')},provenance='Synthetic Q-ball sensing medium with zero aerodynamic load; no mission atmosphere calibration')
    c['stage_downlinks']=stage_downlinks(c['radius_m'])
    c['telemetry_downlink']=downlink(c['radius_m']);c['cm_panel']=panel();c['spacecraft_indications']=indications();c['iu_cooling']=cooling();c['telemetry_calibration']=calibration()
    c['propulsion']['stages']['SII']['feed_isolation']=feed_isolation()
    c['propulsion']['stages']['SII']['tank_feed']=tank_feed(c['propulsion']['stages']['SII']['fuel_kg'])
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
        ic=vehicle['iu_cooling'];cc=ic['configuration'];sc=vehicle['spacecraft_indications'];tm=vehicle['telemetry_calibration']
        eds=vehicle['eds_rates']
        qb=vehicle['qball']
        tf=p['tank_feed']['SII'];tc=tf['configuration']
        service=p['services']['SIVB'];scfg=service['configuration']
        routing=vehicle['sii_control_routing']
        panel_state=vehicle['cm_panel']
        radio=vehicle['telemetry_downlink']
        checks=dict(downlink_received=radio['received']>0,downlink_accounting=radio['sent']==radio['received']+radio['lost']+int(radio['pending'] is not None),downlink_energy=abs(radio['used_j']+radio['battery_j']-radio['configuration']['battery_j'])<1e-5,downlink_payload=set(radio['last_received']['words'])=={'SIC','SII','SIVB','IU'} if radio['last_received'] else False,panel_connection=sc['cm_panel_connected'],downlink_connection=tm['rf_transport_connected'],panel_energy=panel_state['energy_j']>0,panel_aft=any(x['lamps']['aft_interstage'] for x in panel_state['transitions']),panel_ullage=any(x['lamps']['ullage'] for x in panel_state['transitions']),panel_sivb=any(x['lamps']['sivb_engine'] for x in panel_state['transitions']),panel_no_spurious_rate=not any(x['lamps']['lv_rate'] for x in panel_state['transitions']),service_contacts={e['address'] for e in service['events']}=={0o31,0o51,0o161,0o22},service_gas_balance=abs(service['helium_kg']+service['vented_kg']-scfg['helium_kg'])<1e-10,service_purge=service['vented_kg']>0,service_restart_ready=service['start_ready'] and service['starts']==1,service_hot_pressurant=q['temperature_k']>cfg['temperature_k'],sii_control_contacts={e['address'] for e in routing['events']}=={0o34,0o76},sii_control_enabled=routing['enabled'],tank_feed_contacts={e['address'] for e in tf['events']}=={0o61,0o54,0o134},tank_feed_gas_balance=abs(tf['gas_kg']+tf['vented_kg']-tf['initial_gas_kg']-tf['fuel_to_gas_kg'])<1e-8,tank_feed_actual_pressurization=tf['fuel_to_gas_kg']>0,tank_feed_electrical_balance=abs(tf['battery_j']+tf['electrical_used_j']-tc['battery_j'])<1e-6,tank_feed_thermal_balance=all(abs((t-tc['initial_feed_temperature_k'])*tc['feed_capacity_j_k']-(h-r))<1e-5 for t,h,r in zip(tf['feed_temperature_k'],tf['feed_heat_j'],tf['feed_removed_j'])),tank_feed_owned=all('SII/'+format(a,'03o') not in p['unmodeled_selector_functions'] for a in (0o61,0o54,0o134)),qball_power_off={e['address'] for e in qb['events']}=={0o177} and not qb['powered'] and not qb['valid'],qball_physical_pressure=qb['dynamic_pressure_pa']>0,eds_contacts={e['address'] for e in eds['events'] if 'address' in e}=={0o157,0o137,0o117,0o161,0o21},eds_inhibited=all(eds['inhibited'].values()),eds_indications_switched=all(eds['indication_switched'].values()),cooling_contacts={e['address'] for e in ic['events'] if 'address' in e}=={0o145,0o105},cooling_water_balance=abs(ic['water_kg']+ic['vented_kg']-cc['water_kg'])<1e-10,cooling_energy_balance=abs((ic['temperature_c']-cc['initial_temperature_c'])*cc['capacity_j_k']-(ic['input_j']-ic['removed_j']))<1e-5,cooling_active=ic['vented_kg']>0 and not ic['tripped'],indication_contacts={e['address'] for e in sc['events']}=={0o174,0o54,0o23,0o163,0o63,0o41,0o176,0o102},aft_indication_observed=any(e['outputs']['aft_a'] and e['outputs']['aft_b'] for e in sc['transitions']),sivb_indication_reset=not sc['enabled']['sivb_a'] and not sc['enabled']['sivb_b'],calibration_contacts={(e['stage'],e['address']) for e in tm['events']}=={('SIC',0o137),('SIC',0o177),('SII',0o3),('SII',0o23),('SIVB',0o112),('SIVB',0o7),('IU',0o42),('IU',0o22)},calibration_reference_delivered=all(e['words'] and all(v==2048 for v in e['words'].values()) for e in tm['events'] if e['calibrating']),calibration_reset=not any(tm['calibrating'].values()),sivb_aux_off_delivered=any(e['address']==0o74 for e in sh['events']) and not sh['flight_mode'],sivb_aux_electrical_balance=abs(sh['battery_j']+sh['electrical_used_j']-shc['battery_j'])<1e-6,sivb_hydraulic_balance=abs(sh['reserve_j']-(shc['capacity_j']*shc['initial_fraction']+sh['input_j']-sh['used_j']-sh['lost_j']))<1e-5,sivb_hydraulic_work=sh['used_j']>0,feed_contacts_observed={e['address'] for e in feed['events'] if 'address' in e}=={0o54,0o134,0o75,0o55,0o122,0o126},feed_closed_after_cutoff=all(all(v) for v in feed['closed']),feed_no_nominal_limiter_trip=not any(feed['tripped']),pogo_contacts_observed={e['address'] for e in pg['events'] if 'address' in e}=={0o5,0o135,0o152,0o146,0o166},pogo_no_nominal_cutoff=not pg['cutoff'],pogo_gas_conserved=abs(pg['gas_kg']+pg['bottle_gas_kg']+pg['leaked_gas_retained_kg']-pc['initial_gas_kg']-pc['bottle_gas_kg'])<1e-9,solid_charge_fire_observed={e['address'] for e in solid['events']}=={0o164,0o124},solid_finite_burn=all(abs(x['burned']-.1)<1e-10 and abs(x['impulse']-2*3.87)<1e-8 for x in solid['rockets']),solid_jettison=p['ullage_jettison']['released'] and any(b['name']==PACK for b in vehicle['released_bodies']),hydraulics_unlocked=h['unlocked'],hydraulic_work_delivered=sum(h['used_j'])>0,hydraulic_work_conserved=all(abs(h['reserve_j'][i]-(hc['capacity_j']*hc['initial_fraction']+h['input_j'][i]-h['used_j'][i]-h['lost_j'][i]))<1e-5 for i in range(5)),fuel_pressure_commands={e['address'] for e in fuel['events']}=={0o2,0o55,0o35},fuel_gas_conserved=abs(fuel['tank_gas_kg']+fuel['bottle_gas_kg']-fc['tank_gas_kg']-fc['bottle_gas_kg'])<1e-9,fuel_gas_transferred=fuel['tank_gas_kg']>fc['tank_gas_kg'],cant_switched_on_and_off=any(e['enabled'] for e in cant_events) and not vehicle['sic_cant']['enabled'],ready_bypass_accepted=any(e.get('address')==0o143 for e in p['engine_relays']['SIVB']['events']) and p['engine_relays']['SIVB']['engine_ready'],sic_selectors_observed=all(any(e.get('stage')==stage and e.get('address')==address for e in p['sic_cutoff_protection']['events']) for stage,address in (('SIC',0o142),('SIC',0o37),('IU',0o61),('IU',0o16),('IU',0o36),('IU',0o21))),sic_no_premature_shutdown=all(e['seconds']>=138.7 for e in p['sic_cutoff_protection']['events'] if 'event' in e),sii_start_ready_cutoff=assess_sii_relays(json.loads(path.read_text()))['passed'],sii_shutdown=not sii['drive'] and p['stages']['SII']['burned']>0,all_pressure_contacts=addresses=={0o152,0o172,0o171,0o167},
            no_invented_gas=abs(q['tank_gas_kg']+q['bottle_gas_kg']-cfg['initial_tank_gas_kg']-cfg['initial_bottle_gas_kg'])<1e-10,
            actual_gas_transfer=q['tank_gas_kg']>cfg['initial_tank_gas_kg'],
            finite_inventory=q['bottle_gas_kg']>=0,original_burn=p['stages']['SIVB']['burned']>0,
            relay_shutdown=not p['engine_relays']['SIVB']['drive'],
            pressure_contacts_owned=all('SIVB/'+format(a,'03o') not in p['unmodeled_selector_functions'] for a in addresses))
    if path.exists():
        links=json.loads(path.read_text())['plant']['stage_downlinks']
        checks.update(stage_radios_detached=all(links['detached'].values()),stage_radios_separation_events={e['stage'] for e in links['events']}=={'SIC','SII'},stage_radios_energy=all(abs(x['battery_j']+x['used_j']-x['configuration']['battery_j'])<1e-5 for x in links['radios'].values()),stage_radios_received=all(x['received']>0 for x in links['radios'].values()),stage_radios_postrelease_payload=all(x['last_received']['words'][name]['attached']==0 for name,x in links['radios'].items()),stage_radios_no_foreign_sensors=all(all(not row for stage,row in x['last_received']['words'].items() if stage!=name) for name,x in links['radios'].items()))
    r['pressure_checks']=checks;r['passed'] &= bool(checks) and all(checks.values())
    (Path(output)/'saturn-interfaces-summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'],checks=r['pressure_checks'])));raise SystemExit(not r['passed'])
