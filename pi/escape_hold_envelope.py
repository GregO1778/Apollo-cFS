"""Necessary attitude-tracking condition on an observed, unchanged trajectory.

The angle between two wind directions cannot exceed twice the attitude
allowance plus the integrated rate limit if both endpoints are in bounds.
This only rules out windows. It does not synthesize attitude or permit release.
"""
import math
from escape_crew_margin import diagnose


def angle(a,b):
    dot=sum(x*y for x,y in zip(a,b,strict=True))
    cross=[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
    return math.atan2(math.hypot(*cross),dot)


def windows(samples,seconds,angle_limit,rate_limit):
    # An invalid pair inside a window rules out every window containing it.
    # Keep the latest left endpoint of any such pair seen so far.
    first=0
    barrier=-1
    candidates=[]
    for j,(t,v) in enumerate(samples):
        if not math.isfinite(t) or len(v)!=3 or not 0<math.hypot(*v)<math.inf:
            raise ValueError('Invalid wind observation')
        if j and t<=samples[j-1][0]:raise ValueError('Reversed clock')
        if j and t-samples[j-1][0]>.020000001:first=j
        while first<j and t-samples[first+1][0]>=seconds-1e-12:first+=1
        for i in range(j-1,max(first-1,barrier),-1):
            time,old=samples[i]
            if angle(old,v)>2*angle_limit+rate_limit*(t-time)+1e-10:
                barrier=i
                break
        if t-samples[first][0]>=seconds-1e-12:
            candidates.append((samples[first][0],t,first>barrier))
    return candidates


def analyze(plant):
    audit=diagnose(plant)
    if not audit['evidence_valid']:raise ValueError('Crew evidence invalid')
    e=plant['escape']
    obs=e['tower_jettison']['simulated_crew_qualification']['observations']
    good=[x for x in obs if x['burnout'] and x['canard_deployed'] and x['airspeed_m_s']>=1]
    runs=windows([(x['seconds'],x['air_velocity_m_s']) for x in good],10,math.radians(5),.05)
    remaining=[r for r in runs if r[2]]
    cm=next(x for x in plant['released_bodies'] if x['name'] in ('CM_ESCAPE','CM_ABORT'))
    impact=cm['impact']['seconds'] if cm.get('impact') else None
    near=[r for r in good if r['angle_deg']<=5]
    return dict(observed_status=audit['status'],hold_s=audit['longest_verified_hold_s'],
                windows=len(runs),ruled_out=len(runs)-len(remaining),
                earliest_not_excluded_s=remaining[0][1] if remaining else None,
                actual_contact_s=impact,
                observed_time_left_s=impact-remaining[0][1] if remaining and impact else None,
                min_total_rate_in_cone=min((x['rate_rad_s'] for x in near),default=None),
                min_total_rate=min((x['rate_rad_s'] for x in good),default=None),
                scope='Necessary continuous-rate bound on recorded wind directions. A different flight path or recovery changes timing. No release authority.')

