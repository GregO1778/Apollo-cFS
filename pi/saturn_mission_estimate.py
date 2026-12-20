"""AS-512 mission-scale starting estimate; no completed calibration claim.

Published scalar inventories anchor the mass budget. Unavailable details are
explicit engineering estimates authorized by the user, not flight measurements.
The generated manifest accompanies every configuration.
"""
import copy,json,math,hashlib
from pathlib import Path
from as512_engine_reference import load
from saturn_mission_reference import initialize_vehicle,mission,frames
from saturn_navigation_acceptance import navigation_configuration
from reference_frames import multiply


def diagonal(v):
    return [[v[i] if i==j else 0. for j in range(3)] for i in range(3)]


def rotation_x(degrees):
    a=math.radians(degrees)/2
    return [math.cos(a),math.sin(a),0.,0.]


def configuration(*,aps=False,controller_gains=None,mixture=False,start_preparation=False,j2_performance=False):
    if type(j2_performance) is not bool:raise ValueError('Explicit Boolean J-2 performance selection required')
    if j2_performance and not mixture:raise ValueError('J-2 performance selection requires mixture control')
    if type(start_preparation) is not bool:raise ValueError('Explicit Boolean start preparation required')
    if start_preparation and not aps:raise ValueError('Start preparation requires physical APS ullage')
    if type(mixture) is not bool:raise ValueError('Explicit Boolean mixture selection required')
    if type(aps) is not bool:raise ValueError('Explicit Boolean APS selection required')
    if controller_gains is not None:
        if not isinstance(controller_gains,(list,tuple)) or len(controller_gains)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in controller_gains):raise ValueError('Two positive finite controller estimates required')
    source=load();m=mission();f=frames(m)
    # Table 16-1/3/5 initial inventories (kg). Remaining mass is represented
    # as inert mass until gas, vent, frost and individual releases are modeled.
    mass_source=json.loads((Path(__file__).parent/'references/as512-mass-source.json').read_text())
    if hashlib.sha256((Path(__file__).parent/mass_source['source_file']).read_bytes()).hexdigest()!=mass_source['sha256']:raise ValueError('Mass source identity mismatch')
    mass_published=mass_source['published']
    oxygen=mass_published['sic_total_kg']-sum(mass_published['sic_other_inventory_kg'].values())
    if oxygen!=mass_source['derived']['oxidizer_in_tank_kg']:raise ValueError('Mass source reconciliation mismatch')
    inventories={
        'SIC':(mass_published['sic_total_kg'],645190.+4318.,oxygen+21126.,616.),
        'SII':(492557.,72674.+104.,382137.+737.,3637.),
        'SIVB':(120695.,19826.+19.,88572.+166.,0.),
    }
    stages={}
    estimates={'SIC':(0.,0.,0.,.35,.15),'SII':(1033000.,245.,5.5,.5,.25),'SIVB':(1001000.,235.,5.,1.,.3)}
    for name,(total,fuel,oxidizer,attached_hardware) in inventories.items():
        thrust,flow,ratio,rise,fall=estimates[name]
        rows=copy.deepcopy(source['si_rows']) if name=='SIC' else [dict(engine_thrust_n=thrust,engine_flow_kg_s=flow,mixture_ratio=ratio) for _ in range(5 if name=='SII' else 1)]
        engines=[]
        for r in rows:
            e={k:r[k] for k in ('engine_thrust_n','engine_flow_kg_s','mixture_ratio')}
            e.update(rise_s=rise,fall_s=fall)
            # Estimated nozzle exit areas, reference pressure matches performance basis.
            e['nozzle']=dict(exit_area_m2=10.5 if name=='SIC' else 4.5,reference_pressure_pa=101325. if name=='SIC' else 0.)
            engines.append(e)
        first=engines[0]
        stages[name]=dict(dry_kg=total-fuel-oxidizer+attached_hardware,fuel_kg=fuel,oxidizer_kg=oxidizer,
            **{k:first[k] for k in ('mixture_ratio','engine_thrust_n','engine_flow_kg_s','rise_s','fall_s')},
            engines=engines,center_engine_index=4 if name!='SIVB' else 0,
            separation_delay_s=.03,engine_out_fraction=.01,aft_interstage_kg=3908. if name=='SII' else 0.)
    geometry={}
    # Table 16-10 dry axial centers. Ancillary inert inventory follows dry center
    # as an estimate. Cylindrical specific inertias stand in for missing tank data.
    specs={'SIC':(9.314,15.,28.,5.,14.),'SII':(47.894,54.,45.,5.,9.),'SIVB':(72.527,77.,71.,3.3,6.)}
    for name,(dry,fuel,ox,radius,length) in specs.items():
        specific=[radius*radius/2,(3*radius*radius+length*length)/12,(3*radius*radius+length*length)/12]
        for part,center in (('dry',dry),('fuel',fuel),('oxidizer',ox)):
            geometry[name+'_'+part]=dict(center_body_m=[center,0.,0.],inertia_per_kg_m2=diagonal(specific))
    payload=2027.+52738.
    geometry['payload']=dict(center_body_m=[(2027.*82.412+52738.*91.437)/payload,0.,0.],inertia_per_kg_m2=diagonal([2.,32.,32.]))
    geometry['SII_AFT']=dict(center_body_m=[41.76,0.,0.],inertia_per_kg_m2=diagonal([25.,15.,15.]))
    actuator=dict(time_constant_s=.08,rate_limit_rad_s=math.radians(5),angle_limit_rad=math.radians(6),initial_rad=0.,provenance='Engineering estimate; uncalibrated actuator response')
    mounts={}
    for name,x,radius in (('SIC',0.,3.),('SII',42.,3.),('SIVB',67.,0.)):
        positions=[(radius,0.),(0.,radius),(-radius,0.),(0.,-radius),(0.,0.)] if name!='SIVB' else [(0.,0.)]
        mounts[name]=[]
        for i,(y,z) in enumerate(positions):
            allocation=[[y/3.,1.,0.],[z/3.,0.,1.]]
            if name!='SIVB' and i==4:allocation=[[0.,0.,0.],[0.,0.,0.]]
            mounts[name].append(dict(location_body_m=[x,y,z],engine_to_body=[1.,0.,0.,0.],allocation=allocation,
                                     pitch_actuator=copy.deepcopy(actuator),yaw_actuator=copy.deepcopy(actuator)))
    axes={name:dict(attitude_gain=1.,rate_gain_s=2.,attitude_sections=[],rate_sections=[]) for name in ('roll','pitch','yaw')}
    fcc=dict(banks={n:copy.deepcopy(axes) for n in ('INITIAL','1','2','3')},initial_bank='INITIAL',state_on_select='retain',provenance='Engineering starting estimate: unity attitude gain, 2 s rate gain, rigid-mode model; not tuned or validated')
    profile=[]
    for h in [-1000.,0.,5000.,10000.,20000.,40000.,60000.,80000.,100000.,200000.,1000000.,100000000.]:
        profile.append(dict(altitude_m=h,density_kg_m3=1.225*math.exp(-h/8500.) if h<100000. else 0.,
            pressure_pa=101325.*math.exp(-h/7000.) if h<100000. else 0.,wind_inertial_m_s=[0.,0.,0.]))
    c=dict(propulsion=dict(stages=stages,payload_kg=payload),geometry=geometry,engines=mounts,fcc=fcc,selector_banks={1:'1',2:'2',3:'3'},
        initial_ladder_words=[0,0,0],position_m=[2*m['semi_major_m'],0.,0.],velocity_m_s=[0.,0.,0.],body_to_inertial=[1.,0.,0.,0.],body_rate_rad_s=[0.,0.,0.],
        radius_m=m['semi_major_m'],mu_m3_s2=3.986032e14,gravity=None,
        atmosphere=dict(radius_m=m['semi_major_m'],angular_velocity_inertial_rad_s=f._local(f.omega),profile=profile,
                        stages={name:dict(drag_area_m2=40. if name!='SIVB' else 17.,center_body_m=[70. if name=='SIC' else 75.,0.,0.]) for name in stages},
                        provenance='Engineering estimate: exponential atmosphere, zero wind, constant CdA; not reconstructed mission weather'),
        releases={name:dict(retained_impulse_body_ns=[1000.,0.,0.],application_point_body_m=[42. if name=='SIC' else 66.,0.,0.]) for name in ('SIC','SII','SII_AFT')},
        provenance='AS-512 mission-scale starting estimate v1; published mass/F1 anchors, documented estimated geometry/control/atmosphere; not calibrated')
    if controller_gains is not None:
        for bank in c['fcc']['banks'].values():
            for axis in bank.values():axis.update(attitude_gain=controller_gains[0],rate_gain_s=controller_gains[1])
        c['fcc']['provenance']=f'Engineering estimate Kp={controller_gains[0]}, Kd={controller_gains[1]} s, no historical trajectory fitting'
    if aps:
        add_estimated_aps(c)
    if mixture:
        from saturn_mixture import add_mission_estimate
        mixture_reference=add_mission_estimate(c)
    if start_preparation:
        from sivb_start_preparation import engineering_configuration
        c['propulsion']['start_preparation']=engineering_configuration()
    if j2_performance:
        from saturn_mixture import add_sivb_mission_estimate
        sivb_reference=add_sivb_mission_estimate(c)
    nav=navigation_configuration();nav['offset_m']=[82.412-geometry['payload']['center_body_m'][0],0.,0.]
    nav['platform_to_inertial']=multiply(rotation_x(m['platform_azimuth_deg']-m['flight_azimuth_deg']),nav['platform_to_inertial'])
    nav['provenance']='Estimated cyclic ST124 mount and counter signs; IU station 82.412 m, platform azimuth from mission catalog'
    nav['allow_sampled_backup']=True
    result=initialize_vehicle(c,nav,rotation_x(90.-m['flight_azimuth_deg']),
        dict(ignition_seconds=10.41,release_seconds=17.2,liftoff_distance_m=.001,provenance='Published ground ignition/release range times shifted to GRR; estimated 1 mm breakwire displacement'))
    result['reconstruction_status']='starting_estimate_not_calibrated'
    component_sum=sum(x['dry_kg']+x['fuel_kg']+x['oxidizer_kg']+x['aft_interstage_kg'] for x in stages.values())+payload+sum(x['propellant_kg'] for x in c['propulsion'].get('ullage',[]))
    result['mass_reconciliation']=dict(component_sum_kg=component_sum,printed_ignition_vehicle_kg=2961860.,difference_kg=component_sum-2961860.,status='cross_unit_reconciled_with_rounding',source='Tables 16-1/16-2, PDF pages 227/228; stage total verified against pounds, LOX derived by inventory balance',reference=mass_source)
    result['data_partition']=dict(initialization=['GRR IU state and clocks','Initial component inventories'],calibration=['F1 standard performance table'],held_out=['Post-GRR trajectory state series','Cutoff and separation event times','Parking-orbit and injection checkpoints'],fit_performed=False,holdout_evaluated=False,policy='Any future use of held-out values to tune parameters must reclassify those values as calibration and select a new validation subset before claiming independent validation.')
    result['assumptions']={
        'measured_or_published':['Table 16 initial mass inventories','Table 5-2 standard F1 performance at 35-38 s','GRR clock, IU reference position and Earth rotation','Table 16-10 axial dry centers and IU station'],
        'derived':['Initial inert remainder = reported stage mass minus listed fuel and oxidizer','Payload combines IU and spacecraft','COM pose from rigid IU lever'],
        'estimated':['All inertia tensors; tank centers and fixed liquid geometry','Ancillary mass lumped with dry structure; no frost/vent mass loss','SII/SIVB performance, nozzle areas and all engine response times','Engine placement, center assignment and gimbal allocation','FCC gains, absence of bending/slosh filters, actuator lag/limits','ST124 mounting/sign/counter mapping','Exponential atmosphere, zero wind and constant drag area','Separation impulses/delays and breakwire travel','Mass at GRR approximated by ground-ignition inventory'],
        'unimplemented':['Full APS attitude control and gas/vent/feed circuits','Physical restart preparation and settling','LES/spacecraft jettison mass changes','Timed resolver conversion'],
        'validation_policy':'No trajectory measurements used for fitting yet; do not claim calibrated or independently validated.'}
    if aps:
        result['assumptions']['estimated'].extend(['APS lumped shared reservoirs separated from inert inventory; positions and inertias estimated','APS exhaust velocity 2850 m/s, valve lag 20/30 ms, rate gain 4 s and relay hysteresis estimated'])
        result['assumptions']['unimplemented'][0]='APS separate fuel/oxidizer feed, redundant valve/electrical failures and gas/vent circuits'
        result['assumptions']['measured_or_published'].append('AS-512 Table 7-4 initial APS inventories; SA-507 manual section 6 nominal 150/70 lbf jets, 70 ms minimum firing and one-degree deadband (not AS-512 calibration)')
        result['reconstruction_status']='engineering_APS_candidate_not_calibrated'
    if mixture:
        result['sii_mixture_reference']=mixture_reference
        result['assumptions']['estimated'].extend(['S-II low-mode Isp 421.6 s, equal engine split, 0.5 s EMR response, pressurization flow lumped with propellant'])
        result['assumptions']['measured_or_published'].append('NASA TM X-69534 p6-3 S-II high total thrust/flow and low four-engine thrust')
    if start_preparation:
        result['assumptions']['estimated'].append('Lumped S-IVB settling/chill/start-charge readiness thresholds and dynamics; previous-slice longitudinal specific-force feedback')
        result['assumptions']['unimplemented']=[('Two-phase settling, pressure/feed/vent dynamics and ignition/mainstage transient reconstruction' if x=='Physical restart preparation and settling' else x) for x in result['assumptions']['unimplemented']]
    if j2_performance:
        result['sivb_performance_reference']=sivb_reference
        result['assumptions']['measured_or_published'].append('S-IVB Table7-1 thrust/component flows and first start/cutoff impulse integrals; S-II valve and buildup times p6-3')
        result['assumptions']['estimated'].append('J-2 first-order response fitted to impulse integrals; S-IVB three-second ignition delay and open-mode constant fuel-flow/Isp approximation')
    return result


def add_estimated_aps(c):
    """Separate known APS inventory from lumped inert mass without adding mass.

    SA-507 is an architecture/nominal reference, not AS-512 calibration.
    The actual AS-512 tank loads come from flight report Table 7-4.
    """
    if 'ullage' in c['propulsion'] or 'aps_control' in c:raise ValueError('APS already configured')
    modules=[];mounts=[];jets=[];total=0.
    for index,(side,pounds) in enumerate(((1.,203.8+126.1),(-1.,203.6+126.1))):
        propellant=pounds*.45359237;total+=propellant
        def engine(lbf):
            thrust=lbf*4.4482216152605
            return dict(thrust_n=thrust,flow_kg_s=thrust/2850.,rise_s=.02,fall_s=.03)
        modules.append(dict(propellant_kg=propellant,**engine(70.),attitude_engines=[engine(150.) for _ in range(3)]))
        c['geometry'][f'SIVB_APS{index+1}']=dict(center_body_m=[67.,0.,3.3*side],inertia_per_kg_m2=diagonal([.1,.1,.1]))
        mounts.append(dict(location_body_m=[67.,0.,3.3*side],direction_body=[1.,0.,0.]))
        rows=[dict(location_body_m=[67.,0.,3.3*side],direction_body=[0.,direction,0.],allocation=[side*direction,0.,direction]) for direction in (1.,-1.)]
        rows.append(dict(location_body_m=[67.,0.,3.3*side],direction_body=[0.,0.,side],allocation=[0.,-side,0.]))
        jets.append(rows)
    dry=c['propulsion']['stages']['SIVB']['dry_kg']-total
    if dry<=0:raise ValueError('Insufficient lumped inert inventory for APS mass split')
    c['propulsion']['stages']['SIVB']['dry_kg']=dry;c['propulsion']['ullage']=modules;c['ullage_mounts']=mounts
    c['aps_control']=dict(attitude_gain=[1.,1.,1.],rate_gain_s=[4.,4.,4.],on_threshold_rad=math.radians(1.),off_threshold_rad=math.radians(.5),minimum_on_s=.07,jets=jets,
        provenance='SA-507 section 6 nominal jet/deadband/minimum pulse architecture; AS-512 Table 7-4 loads; estimated placement, gain, hysteresis, response and lumped shared feed, not flight calibration')
    c['provenance']+='; optional estimated physical APS, known inventory split from inert mass'


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--aps',action='store_true');p.add_argument('--mixture',action='store_true');p.add_argument('--start-preparation',action='store_true');p.add_argument('--j2-performance',action='store_true');p.add_argument('--controller-gains',type=float,nargs=2);a=p.parse_args()
    result=configuration(aps=a.aps,controller_gains=a.controller_gains,mixture=a.mixture,start_preparation=a.start_preparation,j2_performance=a.j2_performance);a.output.mkdir(parents=True,exist_ok=False)
    for key in ('vehicle_config','navigation_config'):(a.output/(key+'.json')).write_text(json.dumps(result[key],indent=2)+'\n')
    (a.output/'manifest.json').write_text(json.dumps({k:v for k,v in result.items() if k not in ('vehicle_config','navigation_config')},indent=2)+'\n')
