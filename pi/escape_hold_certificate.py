"""Necessary rotation bounds for every possible hold endpoint on a saved wind path."""
from bisect import bisect_left
import math
from escape_hold_envelope import angle


def certificate(samples, deployed, deadline, duration=10., cone=5., rate=.05):
    if not all(math.isfinite(x) for x in (deployed,deadline,duration,cone,rate)) or not (
            duration>0 and 0<=cone<90 and rate>=0 and deployed+duration<=deadline):
        raise ValueError('Invalid hold bounds')
    times=[t for t,v in samples]
    if not samples or times[-1]<deadline or any(b<=a for a,b in zip(times,times[1:])):
        raise ValueError('Incomplete or reversed sample timeline')
    for t,v in samples:
        if not math.isfinite(t) or len(v)!=3 or not 1<=math.hypot(*v)<math.inf:
            raise ValueError('Invalid air vector')
    # If two observations violate the necessary angular distance bound,
    # every hold ending in [later, earlier+duration] contains that pair.
    # A connected chain of these intervals also rules out inter-sample endings.
    limit=deployed+duration
    proof=[]
    for j,(end,v) in enumerate(samples):
        if end>limit or (proof and limit>=deadline):
            break
        i0=bisect_left(times,max(deployed,limit-duration))
        for i in range(j-1,i0-1,-1):
            start,u=samples[i]
            if start+duration<limit or (proof and start+duration==limit):
                break
            distance=angle(u,v)
            minimum=(distance-2*math.radians(cone))/(end-start)
            if distance>2*math.radians(cone)+rate*(end-start)+1e-10:
                proof.append(dict(first=i,last=j,start_s=start,end_s=end,minimum_rate=minimum))
                limit=start+duration
                break
    return dict(excluded=bool(proof) and limit>=deadline,deadline=deadline,covered_until=limit if proof else None,
                rate=rate,cone=cone,duration=duration,deploy=deployed,pairs=proof)


def check(samples,report):
    """Verify a certificate using normalized dot products and no search."""
    bound=report['deploy']+report['duration']
    for index,p in enumerate(report['pairs']):
        if not 0<=p['first']<p['last']<len(samples):
            raise ValueError('Invalid witness indices')
        t,u=samples[p['first']]
        s,v=samples[p['last']]
        if not (t==p['start_s'] and s==p['end_s'] and report['deploy']<=t<s<=bound<=t+report['duration'] and (not index or bound<t+report['duration'])):
            raise ValueError('Non-covering witness')
        a=math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(u,v))/(math.hypot(*u)*math.hypot(*v)))))
        required=(a-2*math.radians(report['cone']))/(s-t)
        if required<=report['rate'] or not math.isclose(required,p['minimum_rate'],abs_tol=1e-8):
            raise ValueError('Rotation bound not violated')
        bound=t+report['duration']
    return bool(report['pairs']) and bound>=report['deadline']
