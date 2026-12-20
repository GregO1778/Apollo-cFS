"""Source-identified Apollo 17 IU reference state and observation conversion.

No controller gains, engine parameters or instrument alignment are inferred.
initial_state alone does not simulate hold-down/release or initialize the LVDC.
initialize_vehicle connects that state to an explicitly supplied pad/vehicle.
"""
import hashlib,json,math
from pathlib import Path
from reference_frames import quaternion,rotate,inverse,vector
from rigid_body import cross
from saturn_reference_frames import SaturnReferenceFrames,finite
ROOT=Path(__file__).resolve().parent
CATALOG_SHA256='c89066207cd94f5062696206470d75a949d6dbef3ae4540f29dca58db6600dac'


def mission():
    raw=(ROOT/'references/as512-mission-reference.json').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=CATALOG_SHA256:raise ValueError('Mission catalog changed without source review')
    data=json.loads(raw)
    for source in data['sources']:
        if hashlib.sha256((ROOT/source['file']).read_bytes()).hexdigest()!=source['sha256']:
            raise ValueError('Mission reference source identity mismatch: '+source['file'])
    return data


def frames(data=None):
    d=mission() if data is None else data
    return SaturnReferenceFrames(latitude_deg=d['latitude_deg'],longitude_deg=d['longitude_deg'],
        flight_azimuth_deg=d['flight_azimuth_deg'],semi_major_m=d['semi_major_m'],flattening=d['flattening'],
        earth_rate_rad_s=math.radians(d['earth_rate_deg_s']),grr_range_seconds=d['grr_range_seconds'],
        provenance='AS-512 report PACSS10/13; Fischer 1960 ellipsoid; archived GFP Earth rate')


def clock():
    d=mission();gmt=d['range_zero_gmt_seconds']+d['grr_range_seconds'];encoded=round(gmt*256)/256
    return dict(range_time_zero_utc=d['range_time_zero_utc'],grr_range_seconds=d['grr_range_seconds'],
        preflight_gmt_seconds=gmt,encoded_preflight_gmt_seconds=encoded,encoding_error_seconds=encoded-gmt,
        physical_grr_timing_verified=False)


def initial_state(body_to_navigation,iu_from_com_body_m):
    """At GRR, map an Earth-fixed IU pad state to COM with explicit rigid offset.

    Caller must supply the actual orientation and IU-COM lever; identity/zero
    are not assumed. The initial body rate includes Earth's rotation.
    """
    d=mission();f=frames(d);q=quaternion(body_to_navigation);arm=vector(iu_from_com_body_m,3,'IU-COM lever')
    iu=f.to_navigation(d['grr_range_seconds'],[d['iu_height_m'],0,0],[0,0,0],[0,0,0])
    omega=f._local(f.omega);body_rate=rotate(inverse(q),omega)
    position=[a-b for a,b in zip(iu['position_m'],rotate(q,arm))]
    velocity=[a-b for a,b in zip(iu['velocity_m_s'],rotate(q,cross(body_rate,arm)))]
    return dict(frame='PACSS13',epoch_range_seconds=d['grr_range_seconds'],iu=iu,position_m=position,
        velocity_m_s=velocity,body_to_inertial=q,body_rate_rad_s=body_rate,
        iu_from_com_body_m=arm,clock=clock(),flight_calibration_verified=False)


def observe(plant,component,offset_from_component_m,simulation_zero_range_seconds):
    """Use the actual rigid IU point, not assembly COM, for report comparisons."""
    origin=finite(simulation_zero_range_seconds,'simulation range epoch')
    point=plant.point_state(component,offset_from_component_m)
    value=frames().geodetic_state(origin+point['seconds'],point['position_m'],point['velocity_m_s'])
    value.update(altitude_reference='Fischer 1960 ellipsoid',reference_point='configured IU mount',
                 component=component,offset_from_component_m=point['offset_from_component_m'],
                 flight_calibration_verified=False)
    return value


def surface_definition():
    """Fischer reference surface expressed in the GRR-fixed PACSS13 frame."""
    d=mission();f=frames(d)
    return dict(semi_major_m=d['semi_major_m'],flattening=d['flattening'],
                axis_inertial=f._local([0.,0.,1.]),
                provenance='AS-512 postflight Fischer 1960 ellipsoid in PACSS13; no terrain')


def initialize_vehicle(vehicle_config,navigation_config,body_to_navigation,pad_sequence):
    """Connect explicit vehicle/mount data to the published IU state at GRR.

    Caller supplies all vehicle, alignment and pad hardware parameters. This
    installs source Earth geometry/rotation/GM, not flight calibration of them.
    """
    import copy
    from saturn_flight import SaturnFlight
    from saturn_navigation import IdealSaturnNavigation
    from gravity_field import GravityField
    c=copy.deepcopy(vehicle_config);nav=copy.deepcopy(navigation_config)
    keys={'ignition_seconds','release_seconds','liftoff_distance_m','provenance'}
    if not isinstance(pad_sequence,dict) or set(pad_sequence)!=keys:raise ValueError('Explicit pad sequence required')
    sensor=IdealSaturnNavigation(**nav)
    d=mission();f=frames(d);q=quaternion(body_to_navigation)
    c['radius_m']=d['semi_major_m'];c['surface']=surface_definition()
    # GFP_DATA_PACK P.MU; source identity is checked by mission().
    c['mu_m3_s2']=3.986032e14
    if c.get('gravity') is not None:
        field=GravityField(c['mu_m3_s2'],c['radius_m'],c['gravity'])
        if any(abs(a-b)>1e-12 for a,b in zip(field.axis,c['surface']['axis_inertial'])):
            raise ValueError('Gravity symmetry axis must be expressed in PACSS13')
    # Validate the supplied complete plant and rigid mount without a time step.
    # The temporary pose is only for computing its mass/geometry properties.
    c.pop('pad',None);c.update(position_m=[2*d['semi_major_m'],0,0],velocity_m_s=[0,0,0],body_to_inertial=q,body_rate_rad_s=[0,0,0])
    probe=SaturnFlight(c);probe.point_state(sensor.component,sensor.offset)
    arm=[a+b-g for a,b,g in zip(probe.geometry[nav['component']]['center'],nav['offset_m'],probe.properties['center'])]
    start=initial_state(q,arm)
    for key in ('position_m','velocity_m_s','body_to_inertial','body_rate_rad_s'):c[key]=start[key]
    c['pad']=dict(copy.deepcopy(pad_sequence),angular_velocity_inertial_rad_s=f._local(f.omega))
    SaturnFlight(c)  # Includes surface-clearance and rotating-pad consistency checks.
    return dict(vehicle_config=c,navigation_config=nav,clock=start['clock'],initial_iu=start['iu'],
                frame='PACSS13',flight_calibration_verified=False,
                limitations=['Caller vehicle, mounting and pad values remain unqualified',
                             'GM uses original GFP P.MU; supplied gravity harmonics are not inferred',
                             'No historical states are injected after initialization'])
