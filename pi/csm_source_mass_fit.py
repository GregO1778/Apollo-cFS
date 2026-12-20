"""Artemis072 TVCMASSPROP NOLEMVAL source-nominal CSM fit.

March 1968 SNA-8-D-027 values, not measured Apollo 17 properties. Pitch/yaw
are averaged. RCS depletion uses the lower-branch material slope as an
explicit estimate, separately from SPS loading. No docked-LM fit is implied.
"""
import math
EMPTY_MASS=23956*.45359237
FULL_MASS=64100*.45359237
BREAK_MASS=15402.17
LOW_SLOPES=(1.54,7.77177,7.77177)

def nominal(mass):
    if type(mass) not in (int,float) or not math.isfinite(mass) or not EMPTY_MASS<=mass<=FULL_MASS:
        raise ValueError('CSM source mass envelope required')
    delta=mass-BREAK_MASS
    slope,ratio=(7.77177,3.46458e-5) if delta<=0 else (1.6096,1.22877e-5)
    return dict(inertia=[25445.+1.54*delta,87450.+slope*delta,87450.+slope*delta],iavg_over_tlx=.30715+ratio*delta)

def tensor(sps_mass,rcs_remaining,rcs_initial):
    for value in (sps_mass,rcs_remaining,rcs_initial):
        if type(value) not in (int,float) or not math.isfinite(value) or value<0:
            raise ValueError('Finite nonnegative spacecraft inventories required')
    if rcs_remaining>rcs_initial:raise ValueError('RCS inventory increased')
    values=nominal(EMPTY_MASS+sps_mass)['inertia'];spent=rcs_initial-rcs_remaining
    return [[values[i]-spent*LOW_SLOPES[i] if i==j else 0. for j in range(3)] for i in range(3)]


def removed_material(sps_before,sps_burned,rcs_burned):
    """Integrate material slopes without subtracting mission-scale tensors."""
    for value in (sps_before,sps_burned,rcs_burned):
        if type(value) not in (int,float) or not math.isfinite(value) or value<0:
            raise ValueError('Finite nonnegative material flow required')
    if sps_burned>sps_before:raise ValueError('SPS outflow exceeds inventory')
    high=min(sps_burned,max(0.,EMPTY_MASS+sps_before-BREAK_MASS));low=sps_burned-high
    values=[1.54*sps_burned,1.6096*high+7.77177*low,1.6096*high+7.77177*low]
    return [[values[i]+rcs_burned*LOW_SLOPES[i] if i==j else 0. for j in range(3)] for i in range(3)]
