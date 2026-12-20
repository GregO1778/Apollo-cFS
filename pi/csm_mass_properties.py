"""Artemis MASSPROP CSM-only mass fits (SNA-8-D-027 source nominal).

Pitch/yaw are represented by their source average. This is not a surveyed
Apollo 17 tensor or a liquid slosh model. SPS loading stays below the source
10,000 lb breakpoint so its published lower-branch material slope applies.
"""
import math
from csm_control_acceptance import configuration
from csm_sps_configuration import configuration as sps_configuration,THRUST

EMPTY_MASS=23956*.45359237
BREAK_MASS=15402.17
SLOPES=[1.54,7.77177,7.77177]

def nominal(mass):
    if type(mass) not in (int,float) or not math.isfinite(mass) or not EMPTY_MASS<=mass<=BREAK_MASS:
        raise ValueError('CSM lower-branch source mass envelope required')
    delta=mass-BREAK_MASS
    return dict(inertia=[25445.+1.54*delta,87450.+7.77177*delta,87450.+7.77177*delta],
                iavg_over_tlx=.30715+3.46458e-5*delta)

def vehicle():
    c=configuration();fuel=600.;oxidizer=1200.;rcs=c['rcs']['fuel_kg']
    # Published SPS-empty CSM mass includes the explicitly retained RCS load.
    c['dry_mass_kg']=EMPTY_MASS-rcs
    full=nominal(EMPTY_MASS+fuel+oxidizer);empty=nominal(EMPTY_MASS)
    c['fuel_inertia_per_kg_m2']=[[SLOPES[i] if i==j else 0. for j in range(3)] for i in range(3)]
    c['dry_inertia_kg_m2']=[[empty['inertia'][i]-rcs*SLOPES[i] if i==j else 0. for j in range(3)] for i in range(3)]
    lever=full['inertia'][1]/full['iavg_over_tlx']/THRUST
    c['sps']=sps_configuration(fuel,oxidizer,lever)
    c['sps']['inertia_per_kg_m2']=[row[:] for row in c['fuel_inertia_per_kg_m2']]
    c['provenance']='Artemis TVCMASSPROP CSM-only low-branch inertia and SPS-empty mass; pitch/yaw averaged, fixed nominal COM and pivot; RCS mass distribution slope estimated equal to SPS slope. Synthetic orbit, not Apollo 17 historical initialization.'
    return c


def return_vehicle(sps_propellant_kg=9000.):
    """Finite preflight return load, with both source mass branches.

    Default load and mixture are engineering estimates, not an Apollo 17 load.
    Fixed COM/pivot remains an explicit approximation; no in-flight refill.
    """
    from csm_source_mass_fit import nominal as complete_fit, FULL_MASS
    if type(sps_propellant_kg) not in (int,float) or not math.isfinite(sps_propellant_kg) or not 0<sps_propellant_kg<=FULL_MASS-EMPTY_MASS:
        raise ValueError('Finite SPS load inside the source CSM mass envelope required')
    c=vehicle();fit=complete_fit(EMPTY_MASS+sps_propellant_kg)
    c['sps']=sps_configuration(sps_propellant_kg/3.,sps_propellant_kg*2./3.,fit['inertia'][1]/fit['iavg_over_tlx']/THRUST)
    c['sps']['inertia_per_kg_m2']=[row[:] for row in c['fuel_inertia_per_kg_m2']]
    c['source_mass_fit']='artemis_csm_nominal'
    # Estimated 900 s RCS correction window, then unchanged 900 s alignment reserve.
    c['approach_midcourse_lead_s']=1800.
    c['provenance']='Artemis TVCMASSPROP CSM-only two-branch inertia; estimated finite initial SPS load, mixture and RCS distribution. Averaged pitch/yaw, fixed COM/pivot; no docked-LM tensor or Apollo 17 calibration.'
    return c
