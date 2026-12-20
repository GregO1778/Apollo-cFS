"""Read-only Artemis P34 target diagnostics with an independent conic check.

Addresses/scaling: pinned Artemis072 MAIN.agc.symtab and P34/P40 source.
Call after P34 has finalized its N81/N45 displays, before P40 overwrites work.
The gate checks numerical consistency, not mission safety or historical flight.
"""
import math
from agc_state_units import decode_arithmetic
from kepler_reference import propagate


def read(computer):
    if computer.program != 'Artemis072':
        raise ValueError('Pinned Artemis072 required')
    def value(address, scale):
        return decode_arithmetic([computer.lib.cpu_memory(a//0o400,a%0o400)
                                  for a in (address,address+1)],scale)
    def vector(address, scale):
        return [value(address+i,scale) for i in (0,2,4)]
    return dict(tig_agc_s=value(0o3412,2**28/100),
                intercept_agc_s=value(0o3655,2**28/100),
                initial_position_m=vector(0o3537,2**29),
                required_velocity_m_s=vector(0o3611,12800),
                target_position_m=vector(0o3414,2**29))


def assess(target, mu, *, endpoint_limit_m=250.):
    """Explicit engineering numerical-consistency gate; never modifies a target."""
    if type(endpoint_limit_m) not in (int,float) or not math.isfinite(endpoint_limit_m) or endpoint_limit_m<=0:
        raise ValueError('Positive finite numerical endpoint limit required')
    start=target['tig_agc_s'];end=target['intercept_agc_s']
    if any(type(t) not in (int,float) or not math.isfinite(t) for t in (start,end)) or end<=start:
        raise ValueError('Ordered finite targeting epochs required')
    destination=target['target_position_m']
    if len(destination)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in destination):
        raise ValueError('Finite three-vector target required')
    state=propagate(target['initial_position_m'],target['required_velocity_m_s'],end-start,mu)
    error=math.dist(state['position_m'],destination)
    return dict(passed=error<=endpoint_limit_m,endpoint_error_m=error,
                endpoint_limit_m=endpoint_limit_m,independent_endpoint=state,
                historical_validation=False,flight_authorization=False)
