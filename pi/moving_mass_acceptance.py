"""Explicit synthetic mass geometry for native/cFS handover verification."""
from mass_properties import MassProperties
from staging import AttachedStage

def configuration():
    from ascent_acceptance import configuration as base
    c=base(variable_mass=True)
    c['mass_properties']['geometry']={
        'retained_dry_center_body_m':[0.,0.,1.],
        'main_fuel_center_body_m':[.6,.2,.3],
        'rcs_fuel_center_body_m':[-.4,0.,1.],
        'stage_dry_center_body_m':[0.,0.,-1.],
        'stage_fuel_center_body_m':[-.3,.1,-1.3]}
    c['mass_properties']['provenance']='Synthetic offset tank/structure centers; not Apollo calibration'
    mp=MassProperties(c['mass_properties'],AttachedStage(c['attached_stage']),c['dry_mass_kg'])
    state=mp.state(c['fuel_kg'],0,c['attached_stage']['fuel_kg'],True)
    c['rigid_body']['inertia_kg_m2']=state['inertia_kg_m2']
    c['rigid_body']['thrust_lever_body_m']=[.1,0,-1.]
    r=c['attached_stage']['rigid_separation']
    for key in ('retained','released'):r[key+'_inertia_kg_m2']=state[key]['inertia_kg_m2']
    r['com_separation_body_m']=[a-b for a,b in zip(state['released']['center_body_m'],state['retained']['center_body_m'])]
    c['instrument_locations']=dict(pipa_body_m=[.2,.1,.4],asa_body_m=[-.1,.2,.3],provenance='Synthetic physical mounts')
    c.setdefault('radar',{}).update(landing_aperture_body_m=[0,0,-.4],rendezvous_aperture_body_m=[0,0,.5])
    c['gravity']=dict(j2=.002,reference_radius_m=1737400.,axis_inertial=[0,0,1],gravity_gradient_torque=True,provenance='Synthetic amplified J2 diagnostic; not lunar calibration')
    c['radar'].update(target_motion='spherical_gravity',target_position_m=[1000,0,1747400.],target_velocity_m_s=[0,1600,0])
    return c
