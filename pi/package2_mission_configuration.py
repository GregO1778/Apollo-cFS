"""Explicit estimated interface overlay for the accepted v17 mission vehicle.

Preserves v17 trajectory parameters; adds physical interface inventories and
source-nominal/estimated hardware. No trajectory checkpoint is fitted here.
"""
import copy,json
from pathlib import Path
from sii_tank_feed import estimate as tank_feed
from sivb_services import estimate as services
from sivb_lox_pressure import estimate as lox_pressure
from sic_fuel_pressure import estimate as fuel_pressure
from sii_control_routing import estimate as routing
from cm_saturn_control import estimate as cm_control
from sii_engine_relays import estimate as sii_relays
from sivb_engine_relays import estimate as sivb_relays
from sic_cutoff_protection import estimate as sic_protection
from sii_hydraulics import estimate as sii_hydraulics
from sivb_hydraulics import estimate as sivb_hydraulics
from sii_feed_isolation import estimate as feed
from sii_pogo import estimate as pogo
from sic_engine_cant import estimate as cant
from saturn_eds_rates import estimate as eds
from saturn_qball import estimate as qball
from saturn_spacecraft_indications import estimate as indications
from saturn_telemetry_calibration import estimate as calibration
from iu_cooling import estimate as cooling
from sivb_solid_ullage import estimate as solids
from saturn_jettison import NAME as PACK
from saturn_flight import SaturnFlight

def configuration():
    c=json.loads(Path('scenarios/as512-estimate-v17/vehicle_config.json').read_text());s=c['propulsion']['stages'];a=s['SII'];b=s['SIVB']
    s['SIC']['fuel_pressure']=fuel_pressure(s['SIC']['fuel_kg']);c['propulsion']['sic_cutoff_protection']=sic_protection(s['SIC']['center_engine_index'])
    a['engine_relays']=sii_relays();a['feed_isolation']=feed();a['tank_feed']=tank_feed(a['fuel_kg'])
    tf=a['tank_feed'];tf['initial_ullage_m3']=.03*a['fuel_kg']/tf['liquid_density_kg_m3']
    flow=max(e['engine_flow_kg_s']/(1+e['mixture_ratio']) for e in a['engines'])
    tf['gas_flow_per_engine_kg_s']=1.2*tf['regulator_pa']/(tf['gas_constant_j_kg_k']*tf['gas_temperature_k'])*flow/tf['liquid_density_kg_m3']
    tf['provenance']+='; mission overlay uses 3 percent initial ullage and ideal-gas replacement flow at maximum configured engine fuel demand with 20 percent flow margin, not trajectory fitting'
    b['engine_relays']=sivb_relays();b['lox_pressure']=lox_pressure(b['oxidizer_kg']);b['services']=services()
    b['services']['helium_kg']=13400.*b['services']['purge_flow_kg_s']*1.2
    b['services']['provenance']+='; mission inventory allocated for 13,400 seconds of continuous configured purge plus 20 percent reserve, included in existing dry mass; endurance estimate, not flight tank calibration'
    c.update(sii_control_routing=routing(),cm_control=cm_control(),sii_hydraulics=sii_hydraulics(),sivb_hydraulics=sivb_hydraulics(),sii_pogo=pogo(),sic_cant=cant(c['engines']['SIC'],s['SIC']['center_engine_index']),spacecraft_indications=indications(),telemetry_calibration=calibration(),eds_rates=eds(),qball=qball(),iu_cooling=cooling())
    c['qball'].update(attachment='tower',mount_body_m=[105.,0.,0.]);c['qball']['provenance']+='; estimated nose location at existing tower center'
    c['iu_cooling']['water_kg']=1.;c['iu_cooling']['provenance']+='; 1 kg included in existing payload, covers 13,400 s at configured 100 W with latent-heat reserve'
    c['iu_cooling']['thermostats']=dict(on_c=22.,off_c=20.5,faults=['healthy','healthy'],provenance='AS512 M.DP25 spare inputs in PIO053; explicit estimated 22/20.5 C redundant hysteresis switches, not recovered flight calibration')
    mass=80.;b['dry_kg']-=mass
    c['propulsion']['ullage_jettison']=dict(mass_kg=mass,supply_v=2300.,capacitance_f=1e-6,charge_resistance_ohm=100000.,leak_resistance_ohm=1e9,minimum_fire_energy_j=1.,release_delay_s=.007,provenance='Source EBW voltage; estimated 80 kg complete package included in existing S-IVB dry inventory, RC and firing delay estimated')
    c['propulsion']['solid_ullage']=solids();c['geometry'][PACK]=dict(center_body_m=[67.,0.,0.],inertia_per_kg_m2=[[10.,0.,0.],[0.,10.,0.],[0.,0.,10.]])
    c['releases'][PACK]=dict(retained_impulse_body_ns=[0.,0.,0.],application_point_body_m=[67.,0.,0.])
    c['provenance']+='; Package 2 explicit estimated interface overlay; source nominal solid ullage, finite services, no historical qualification inferred'
    SaturnFlight(c)
    return c

