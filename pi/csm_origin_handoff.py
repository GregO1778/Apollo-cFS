"""Transactional translation between nonrotating, identically oriented origins.

Caller supplies a source-traceable origin state and destination field. This is
physical-model state transfer, not an AGC state-vector load or return guidance.
"""
import copy,math
from csm_rcs_vehicle import CsmRcsVehicle
from ephemeris_gravity import EphemerisGravity,at
from gravity_field import GravityField
from reference_frames import vector


def transfer(vehicle,gravity,*,origin_position_m,origin_velocity_m_s,
             origin_acceleration_m_s2,frame_basis,acceleration_tolerance_m_s2,
             gradient_tolerance_s2):
    if not isinstance(vehicle,CsmRcsVehicle) or vehicle.fault:raise ValueError('Healthy CM/SM required')
    if not isinstance(gravity,GravityField):raise ValueError('Explicit destination gravity required')
    if vehicle.entry_environment or vehicle.earth_landing or vehicle.external_wrench is not None:
        raise ValueError('Origin transfer requires free flight without entry or attached external loads')
    if not isinstance(frame_basis,str) or not frame_basis.strip():raise ValueError('Identical nonrotating axes and shared epoch provenance required')
    for x in (acceleration_tolerance_m_s2,gradient_tolerance_s2):
        if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Positive finite independent error limits required')
    if isinstance(vehicle.gravity,EphemerisGravity) and isinstance(gravity,EphemerisGravity):
        if any(vehicle.gravity.ephemeris[k]!=gravity.ephemeris[k] for k in ('frame','epoch')):
            raise ValueError('Ephemerides must declare the same axes and epoch')
    r=vector(origin_position_m,3,'New origin position in old frame')
    v=vector(origin_velocity_m_s,3,'New origin velocity in old frame')
    a=vector(origin_acceleration_m_s2,3,'New origin acceleration in old frame')
    position=[x-y for x,y in zip(vehicle.position,r)];velocity=[x-y for x,y in zip(vehicle.velocity,v)]
    if math.hypot(*position)<=gravity.radius:raise ValueError('Destination surface intersection')
    old=at(vehicle.gravity,vehicle.seconds);new=at(gravity,vehicle.seconds)
    expected=[x-y for x,y in zip(old.acceleration(vehicle.position),a)]
    acceleration_error=math.dist(expected,new.acceleration(position))
    g0=old.gradient(vehicle.position);g1=new.gradient(position)
    gradient_error=max(abs(g0[i][j]-g1[i][j]) for i in range(3) for j in range(3))
    if acceleration_error>acceleration_tolerance_m_s2 or gradient_error>gradient_tolerance_s2:
        raise ValueError('Destination gravity is inconsistent with origin acceleration or tidal field')
    candidate=vehicle._transaction_copy();candidate.config=copy.deepcopy(vehicle.config)
    candidate.position=position;candidate.velocity=velocity;candidate.gravity=copy.deepcopy(gravity)
    candidate.config.update(position_m=position[:],velocity_m_s=velocity[:],mu_m3_s2=gravity.mu,radius_m=gravity.radius,gravity=copy.deepcopy(gravity.config))
    if isinstance(gravity,EphemerisGravity):candidate.config['third_body_ephemeris']=copy.deepcopy(gravity.ephemeris)
    else:candidate.config.pop('third_body_ephemeris',None)
    record=dict(seconds=vehicle.seconds,frame_basis=frame_basis,origin_position_m=r,
        origin_velocity_m_s=v,origin_acceleration_m_s2=a,old_position_m=vehicle.position[:],
        new_position_m=position[:],old_velocity_m_s=vehicle.velocity[:],new_velocity_m_s=velocity[:],
        acceleration_error_m_s2=acceleration_error,gradient_error_s2=gradient_error,
        acceleration_tolerance_m_s2=acceleration_tolerance_m_s2,gradient_tolerance_s2=gradient_tolerance_s2,
        computer_state_modified=False,historical_return_validated=False)
    return candidate,record
