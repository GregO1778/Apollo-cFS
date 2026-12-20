"""Explicit stationary Moon/Sun PAD fixture for synthetic Earth-entry tests.

This prevents an all-zero Moon position from causing a false sphere change.
It is NOT Apollo 17 ephemeris data. Flight loads remain a separate requirement.
"""
from agc_state_units import encode
from agc_p27 import apply_block


def words():
    # Artemis TIMEMO=2033; VECOEM=2036. Nine-degree Horner polynomial,
    # final VSL2: constant coefficient is Moon position scaled at B-31.
    # TIMEMO is TP; ten DP vectors occupy sixty words.
    lunar=[0]*54+encode(384400000.,2**31)+[0]*4
    solar=encode(149600000000.,2**38)+[0]*4
    # Nonzero transverse VESO defines the solar orbital plane. OMEGAES=0
    # deliberately selects a stationary Sun for this short synthetic fixture.
    velocity=[0]*2+encode(30000.,51200.)+[0]*2
    return [0]*3+lunar+solar+velocity+[0]*2


def load(computer):
    if computer.program!='Artemis072':raise ValueError('Artemis synthetic ephemeris required')
    values=words();updates=[];offset=0
    while offset<len(values):
        address=0o2033+offset;n=min(18,len(values)-offset,0o400-address%0o400)
        updates.append(apply_block(computer,address,values[offset:offset+n]));offset+=n
    return dict(passed=all(x['passed'] for x in updates),updates=updates,
                source='Artemis072/LUNAR_AND_SOLAR_EPHEMERIDES_SUBROUTINES.agc pp789-791 and symbol addresses',
                moon_position_m=[384400000.,0.,0.],sun_position_m=[149600000000.,0.,0.],
                provenance='Stationary engineering fixture in reference axes, zero TIMEMO/TEPHEM, no historical epoch or trajectory fitting',
                historical_ephemeris=False)


def gravity():
    # ORBITAL_INTEGRATION.agc: MUEARTH=3.986032e10 m^3/cs^2;
    # J2REQSQ=1.75501139e21 = MU*J2*RE^2. Same Earth pole as UNITW.
    return dict(j2=1.75501139e21/(3.986032e10*6378166.**2),
                reference_radius_m=6378166.,axis_inertial=[0.,0.,1.],gravity_gradient_torque=False,
                provenance='J2 derived from Artemis J2REQSQ/MUEARTH, synthetic +Z pole; no lunar/solar differential forces or J3/J4 in vehicle model')
