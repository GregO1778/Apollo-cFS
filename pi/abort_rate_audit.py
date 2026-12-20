"""Independent attitude displacement test on a recorded abort, no controller inputs."""
import math

def audit(plant):
    q=plant["escape"]["tower_jettison"]["simulated_crew_qualification"]
    gate=q["configuration"]
    if (gate["maximum_angle_deg"],gate["maximum_rate_rad_s"],gate["hold_s"])!=(5,.05,10):
        raise ValueError("Unexpected gate")
    rows=[r for r in q["observations"] if r["canard_deployed"]]
    if len(rows)<2 or rows[-1]["seconds"]-rows[0]["seconds"]<10:
        raise ValueError("Short trajectory")
    limit=rows[0]["seconds"]+10
    intervals=0
    minimum=math.inf
    transverse=[]
    for r in rows:
        if abs(math.hypot(*r["body_to_inertial"])-1)>1e-8 or not all(map(math.isfinite,[*r["body_to_inertial"],*r["body_rate_rad_s"],r["seconds"],r["angle_deg"]])):
            raise ValueError("Invalid state")
        if r["angle_deg"]<=5:
            transverse.append(math.hypot(*r["body_rate_rad_s"][1:]))
    for a,b in zip(rows,rows[1:]):
        dt=b["seconds"]-a["seconds"]
        if not 0<dt<=.020000001:
            raise ValueError("Lost attitude samples")
        u,v=a["body_to_inertial"],b["body_to_inertial"]
        # Double-cover invariant shortest rotation from quaternion chords.
        d=4*math.asin(min(math.dist(u,v),math.dist(u,[-x for x in v]))/2)
        minimum=min(minimum,d/dt)
        # A 10 s interval containing both samples cannot obey a continuous
        # angular speed limit when their separation exceeds rate times dt.
        if b["seconds"]<=limit and d>.05*dt+1e-9:
            intervals+=1
            limit=max(limit,a["seconds"]+10)
    return dict(start_s=rows[0]["seconds"],end_s=rows[-1]["seconds"],observations=len(rows),
                witnesses=intervals,minimum_interval_rate_rad_s=minimum,
                minimum_in_cone_pitch_yaw_rad_s=min(transverse,default=None),
                all_hold_windows_excluded=limit>=rows[-1]["seconds"] and intervals>0)
