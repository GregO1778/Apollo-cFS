"""Explicit estimated hardware overlay; no trajectory fitting or calibration claim.

All added inventories are contained in the existing dry mass. Thermodynamic
transfers subsequently change that retained mass through the propulsion model.
This opt-in configuration leaves archived mission configurations unchanged.
"""
import copy
from saturn_flight import SaturnFlight
from saturn_downlink import estimate as radio
from cm_saturn_panel import estimate as panel


def install(vehicle):
    c=copy.deepcopy(vehicle);p=c['propulsion'];s=p['stages']['SIVB']
    additions=('fcc_power','restart_alert','command_receiver','telemetry_downlink')
    if any(k in c for k in additions) or any(k in s for k in ('tank_vents','repressurization','point_level','passivation')):
        raise ValueError('Remaining hardware already configured; explicit review required')
    c['fcc_power']=dict(supply=True,trip_policy='any',failed_open=[],failed_closed=[],provenance='Estimated independent A/B trip contacts, either disconnects FCC power; source IU133/044 identities')
    c['restart_alert']=dict(relay_powered=True,failed_open=False,failed_closed=False,connected=True,voltage_v=28.,minimum_v=18.,resistance_ohm=280.,provenance='Estimated 28 V lamp load and relay threshold; source IU172/005 identities')
    c['command_receiver']=dict(powered=True,initial_enabled=False,failed_enable=False,shorted_enable=False,stuck_reset=False,transfer_s=.175,provenance='Decoded LVDA boundary only; NASA TM X-53350 175 ms command interval, estimated enable relay; no RF decoding claim')
    def firing():return dict(circuits={str(i):dict(powered=True,failed=False,delay_s=.015+i*.005) for i in (1,2)},response=dict(threshold=.6,discharge_tau_s=.02,provenance='Estimated redundant firing energy and 20/25 ms response; not recovered ordnance calibration'))
    for stage in p['stages'].values():stage.setdefault('engine_power',dict(powered=True,failed=False,provenance='Estimated fail-closed engine supply; independent per-engine faults supported'))
    for stage in ('SIC','SII'):p['stages'][stage].setdefault('separation_power',firing())
    p.setdefault('aft_interstage_power',firing())
    if 'tower' in c:c['tower'].setdefault('firing_power',firing())
    if {'spacecraft_indications','eds_rates'}<=set(c):c.setdefault('cm_panel',panel())
    if 'ullage' in p:
        for module in p['ullage']:module.setdefault('hardware',dict(powered=True,failed_closed=[],failed_open=[],provenance='Estimated retained requests, spring-closed healthy valves and independently stuck valves; shared APS tank'))
    if 'aps_control' in c:c['aps_control'].setdefault('mode_contacts',dict(powered=True,failed_open=[],shorted=[],provenance='Estimated powered redundant burn-mode contacts, either asserted inhibits coast pitch/yaw; retained state'))
    if 'continuous_vent' in p:p['continuous_vent'].setdefault('hardware',dict(powered=True,failed_coils=[],stuck=dict(orifice='healthy',override='healthy'),provenance='Estimated mechanically latched CVS valves; power loss retains position, lost coil pulses are not replayed'))
    if 'ullage_jettison' in p:p['ullage_jettison'].setdefault('hardware',dict(powered=True,failed_charge=False,failed_fire=False,shorted_charge=False,shorted_fire=False,provenance='Estimated common command/charge supply and retained relay contacts; stored capacitor leaks while unpowered, committed release persists'))
    c['telemetry_downlink']=radio(c['radius_m'])
    c['telemetry_downlink']['antenna_switch']=dict(initial='omni',eirp_dbm=dict(high=40.,low=35.,omni=30.),failed_paths=[],provenance='Estimated EIRPs, ideal pointing; antenna mechanical calibration remains separate')
    c['telemetry_downlink']['ccs_subcarrier']=dict(failed_inhibit=False,stuck_inhibited=False,provenance='Explicit CCS telemetry channel; independent PCM and uplink are not inhibited')
    banks={int(k):v for k,v in c['selector_banks'].items()}
    for point in (4,6):
        if point not in banks:
            key='ESTIMATED_'+str(point);c['fcc']['banks'][key]=copy.deepcopy(c['fcc']['banks'][banks[3]]);banks[point]=key
    c['selector_banks']=banks
    c['selector_hardware']=dict(powered=True,failed_coils=[],stuck_point=None,provenance='Estimated mechanically retained one-bank selector, independent coil supply, failed coil and jam; no replay of pulses lost during outage')
    # Preserve existing measured high/low propulsion points. This only adds
    # fail-in-place pneumatic power and an explicitly estimated relay response.
    s['mixture_control']['pu_power']=dict(enabled=True,failed=False,provenance='Estimated initial enabled PU supply and fail-in-place valve response')
    p['start_preparation']['physical_tank']=dict(capacity_kg=1.,vent_tau_s=.5,provenance='Estimated effective 1 kg hydrogen start charge in existing dry mass; balanced discharge and lumped phase conversion')
    p['start_preparation'].setdefault('hardware',dict(powered=True,failed=[]))
    volume=.03*s['fuel_kg']/70.
    def valve():return dict(initial_open_fraction=0.,travel_tau_s=.05,conductance_kg_s_pa=1e-5,powered=True,failed_coils=[],stuck=False,provenance='Estimated retained-latch actuator, close dominance, 50 ms response and conductance')
    s['tank_vents']=dict(initial_fuel_kg=s['fuel_kg'],initial_lh2_gas_kg=300000.*volume/(4124.*30.),initial_ullage_m3=volume,liquid_density_kg_m3=70.,temperature_k=30.,gas_constant_j_kg_k=4124.,minimum_feed_pa=100000.,ambient_pa=0.,lh2=valve(),lox=valve(),provenance='Estimated 3 percent initial ullage at 300 kPa, isothermal hydrogen, shared LOX helium; balanced vent resultant, no flight calibration')
    s['repressurization']=dict(ambient_gas_kg=2.,cryo_gas_kg=2.,gas_constant_j_kg_k=2077.,ambient_temperature_k=300.,cold_temperature_k=30.,initial_temperature_k=30.,heat_capacity_j_k=10000.,heat_loss_w_k=500.,fuel_flow_kg_s=.02,mixture_ratio=6.,fuel_heat_j_kg=1e8,heat_efficiency=.1,maximum_temperature_k=1000.,valve_tau_s=.02,gas_flow_kg_s=1.,lh2_target_pa=300000.,lox_target_pa=300000.,powered=True,failed_contacts=[],initial_ambient_mode=True,initial_ambient_closed=True,provenance='Estimated two 2 kg pressurant supplies in dry mass, finite burner and lumped exchanger; values are not flight-qualified')
    s['point_level']=dict(fuel_kg=.001*s['fuel_kg'],oxidizer_kg=None,delay_s=.025,powered=True,failed_arm=False,stuck=dict(fuel='healthy',oxidizer='healthy'),provenance='Estimated 0.1 percent initial fuel threshold and 25 ms confirmation, source006 arming; not a fitted cutoff target')
    s['passivation']=dict(helium_kg=.1,helium_flow_kg_s=.01,fuel_flow_kg_s=.2,oxidizer_flow_kg_s=.4,fuel_exhaust_m_s=50.,oxidizer_exhaust_m_s=30.,valve_tau_s=.1,maximum_engine_fraction=.01,powered=True,failed_contacts=[],stuck_open=False,location_body_m=list(c['engines']['SIVB'][0]['location_body_m']),direction_body=[1.,0.,0.],provenance='Estimated finite passivation discharge through engine location, axial resultant and 100 ms response; not flight calibration')
    c['provenance']+='; remaining hardware engineering estimates; banks4/6 explicitly reuse bank3 coefficients pending control calibration; no flight qualification inferred'
    SaturnFlight(c)
    return c


def configuration():
    from package2_mission_configuration import configuration as base
    return install(base())


def install_recorded_receivers(vehicle):
    """Enable the eight missing receiver types from the connected 350-event log.

    Preserve the recorded power, relay and sensor models outside these paths.
    The comprehensive hardware experiment remains available separately.
    """
    expanded=install(vehicle)
    c=copy.deepcopy(vehicle)
    for key in ('restart_alert','command_receiver','selector_banks','selector_hardware','fcc'):
        c[key]=expanded[key]
    p=c['propulsion']
    full=expanded['propulsion']
    p['start_preparation']=full['start_preparation']
    for key in ('mixture_control','tank_vents','repressurization','point_level'):
        p['stages']['SIVB'][key]=full['stages']['SIVB'][key]
    p['stages']['SIVB']['tank_vents']['engine_return']=dict(max_kg_s=.41,temperature_k=90.,target_pa=31*6894.757293,
        provenance='S-IVB-506N section 8 table 8-1, NASA 19700025070. Estimated 0.41 kg/s ceiling, 90 K effective mixed return and 31 psia regulation for both burns. No AS-512 calibration.')
    c['provenance']+='; connected receiver estimates only, FCC points 4 and 6 use bank 3 coefficients'
    SaturnFlight(c)
    return c
