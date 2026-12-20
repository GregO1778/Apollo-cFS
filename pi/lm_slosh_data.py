"""Source-indexed 1968 LM propellant oscillator tables and tank stations.

R-567 section 6, printed 6-32/33 and 6-66. These are not LM-12 calibration.
The source calls SDELC a damping ratio but prints units of 1/sec; consequently
this module records the discrepancy and requires an explicit damping ratio
when constructing a dynamical model. It does not silently resolve the units.
"""
import math
from lm_control_data import verify_source, SOURCE_SHA256, mass_properties
from propellant_slosh import PropellantSlosh

TABLES={
 'descent':dict(radius_m=.6477,
    oxidizer_kg=[0,199.4,373.8,461.,498.4,523.4,535.8,535.8,498.4,398.8,0],
    fuel_kg=[0,125.1,234.6,289.3,312.8,328.4,336.2,336.2,312.8,250.2,0],
    frequency_factor=[1,1.09,1.16,1.23,1.29,1.33,1.35,1.38,1.44,1.56,2.5],
    attachment_x_m=[-.246,-.246,-.246,-.227,-.200,-.155,-.071,.039,.155,.226,.246],
    tanks=[('fuel',[4.0674,1.3716,0]),('fuel',[4.0674,-1.3716,0]),
           ('oxidizer',[4.0674,0,1.3716]),('oxidizer',[4.0674,0,-1.3716])]),
 'ascent':dict(radius_m=.62738,
    oxidizer_kg=[0,115.3,230.5,317.,389.,432.2,446.6,439.4,389.,273.7,0],
    fuel_kg=[0,72.4,144.9,199.2,244.4,271.6,280.7,276.1,244.4,172.,0],
    frequency_factor=[1,1.06,1.10,1.14,1.18,1.22,1.27,1.33,1.43,1.64,2.30],
    attachment_x_m=[0.]*11,
    tanks=[('oxidizer',[5.7914,1.1308,0]),('fuel',[5.7914,-1.8099,0])])}


def sample(stage,fraction,axial_specific_force_m_s2):
    if stage not in TABLES:raise ValueError('Known LM stage required')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in (fraction,axial_specific_force_m_s2)) or not 0<=fraction<=1 or axial_specific_force_m_s2<0:
        raise ValueError('Tank fraction in [0,1] and nonnegative axial specific force required')
    table=TABLES[stage];i=min(9,int(fraction*10));t=fraction*10-i
    def interpolate(name):return (1-t)*table[name][i]+t*table[name][i+1]
    frequency=interpolate('frequency_factor')*math.sqrt(axial_specific_force_m_s2/table['radius_m'])
    return dict(fraction=fraction,frequency_rad_s=frequency,
        tanks=[dict(propellant=role,mass_kg=interpolate(role+'_kg'),
                    attachment_station_m=[station[0]+interpolate('attachment_x_m'),*station[1:]]) for role,station in table['tanks']],
        source_sha256=SOURCE_SHA256,source_pages=['6-32','6-33','6-66'],
        printed_damping_value=.1 if fraction<=.02 else .005,
        damping_units_resolved=False,apollo17_calibrated=False)


def fixed_fill_model(stage,fraction,axial_specific_force_m_s2,*,damping_ratio):
    """Build an explicit constant-fill diagnostic, never a depletion model."""
    verify_source();data=sample(stage,fraction,axial_specific_force_m_s2);mass=mass_properties(stage,fraction)
    modes=[dict(mass_kg=tank['mass_kg'],attachment_m=[a-b for a,b in zip(tank['attachment_station_m'],mass['com_station_m'])],
                frequency_rad_s=data['frequency_rad_s'],damping_ratio=damping_ratio,
                displacement_m=[0.,0.],velocity_m_s=[0.,0.]) for tank in data['tanks'] if tank['mass_kg']>0]
    if not modes:raise ValueError('No slosh mass at the empty/full table endpoint')
    return PropellantSlosh(mass['mass_kg'],mass['inertia_kg_m2'],modes)
