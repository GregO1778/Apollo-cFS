"""Engineering APS damping estimate from inertia and available jet torque.

Linearize the relay at its declared one-degree switching threshold: K=T/e.
Critical damping gives Kd/Kp=2*sqrt(I*e/T). This is a model-design estimate,
not an identified flight coefficient or a fit to a historical trajectory.
"""
import copy
import math
from rigid_body import cross
from saturn_flight import SaturnFlight


def critical_rate_gain(inertia, torque, threshold):
    if any(type(x) not in (int,float) or not math.isfinite(x) or x<=0
           for x in (inertia,torque,threshold)):
        raise ValueError('Positive finite inertia, restoring torque and threshold required')
    return 2*math.sqrt(inertia*threshold/torque)


def estimate(configuration):
    p=SaturnFlight(copy.deepcopy(configuration))
    if p.aps is None:raise ValueError('Configured APS required')
    # Inventory corners are built from configuration alone, not observed flight
    # states. Keep the payload and APS inventory; remove released lower hardware.
    for n in ('SIC','SII'):p.propulsion.stages[n]['attached']=False
    p.propulsion.interstage_released=True
    if p.propulsion.jettison:p.propulsion.jettison.released=True
    if p.tower:
        p.propulsion.payload-=p.tower['configuration']['mass_kg']
        p.tower['released']=True
    cases=[]
    for fraction in (1.,0.):
        for k in ('fuel','oxidizer'):
            p.propulsion.stages['SIVB'][k]=configuration['propulsion']['stages']['SIVB'][k+'_kg']*fraction
        properties=p._properties(p._masses())
        torques=[]
        for axis in range(3):
            restoring=[]
            for sign in (-1,1):
                total=0.
                for i,rows in enumerate(p.aps.jets):
                    for j,row in enumerate(rows):
                        if row['allocation'][axis]*sign>0:
                            thrust=p.propulsion.ullage.engines[i]['attitude'][j]['config']['thrust_n']
                            arm=[a-b for a,b in zip(row['location'],properties['center'])]
                            total+=cross(arm,[thrust*d for d in row['direction']])[axis]
                if total*sign>=0:raise ValueError('APS allocation does not restore this axis')
                restoring.append(abs(total))
            torques.append(min(restoring))
        gains=[critical_rate_gain(properties['inertia'][i][i],torques[i],p.aps.on) for i in range(3)]
        cases.append(dict(propellant_fraction=fraction,inertia=properties['inertia'],
                          center_m=properties['center'],restoring_torque_nm=torques,rate_gain_s=gains))
    return dict(rate_gain_s=[max(c['rate_gain_s'][i] for c in cases) for i in range(3)],
                inventory_corners=cases,engineering_estimate=True,historical_calibration=False,
                limitations=['Relay linearization omits pulse limit cycles and cross-axis coupling',
                             'Configuration inertia, jet placement and switching threshold are estimates',
                             'Full original-controlled execution remains required'])


def balanced_gains(configuration):
    """Equal small-signal angular frequency across unlike physical axes.

    The former unit attitude gains gave different accelerations per error on
    each axis. Normalize to the fastest full-inventory axis and retain constant
    gains throughout flight. This is an explicit design reconstruction, not the
    Apollo FCC resistor values. It reads no simulated or historical trajectory.
    """
    report=estimate(configuration);corners=report['inventory_corners']
    full=corners[0]
    ratios=[full['inertia'][i][i]/full['restoring_torque_nm'][i] for i in range(3)]
    kp=[x/min(ratios) for x in ratios]
    kd=[max(c['rate_gain_s'][i]*math.sqrt(kp[i]) for c in corners) for i in range(3)]
    return dict(attitude_gain=kp,rate_gain_s=kd,engineering_estimate=True,
                method='Equal configuration-derived full-inventory linear angular frequency; critical damping at inventory corners',
                historical_calibration=False,derivation=report,
                limitations=['Fixed gains do not reproduce Apollo electronics',
                             'Relay and cross-axis behavior require integrated execution tests'])
