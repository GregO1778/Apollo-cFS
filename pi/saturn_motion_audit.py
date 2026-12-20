"""Independent interval audit of 1 Hz inertial payload observations.

Sensitivity envelope (engineering estimates, not sensor specifications):
10 m position norm, 0.02 m/s velocity norm, 1 ms per epoch, 20 ppm GM.
Residual includes drag, support, rotation and nonspherical gravity.
"""
import math

def audit(samples, mu, threshold=1.0):
    if len(samples)<2 or not (0<mu<1e16 and 0<threshold<100):
        raise ValueError("Invalid motion inputs")
    for row in samples:
        if len(row)!=7 or not all(math.isfinite(v) for v in row):
            raise ValueError("Invalid sample")
    spans=[]
    uncertain=[]
    margin=math.inf
    for i,(a,b) in enumerate(zip(samples,samples[1:])):
        dt=b[0]-a[0]
        if abs(dt-1)>.005:
            raise ValueError(f"Missing or shifted sample {i+1}")
        mid=[(u+v)/2 for u,v in zip(a[1:4],b[1:4])]
        radius=math.hypot(*mid)
        if radius<6e6:
            raise ValueError("Outside Earth envelope")
        dv=[v-u for u,v in zip(a[4:],b[4:])]
        residual=math.hypot(*(v/dt+mu*x/radius**3 for v,x in zip(dv,mid)))
        # Spectral norm of the point gravity Jacobian is 2 GM / r^3.
        r=radius-10
        bound=(.04+.002*math.hypot(*dv)/dt)/(dt-.002)+20*mu/r**3+2e-5*mu/r**2
        margin=min(margin,abs(residual-threshold)-bound)
        if abs(residual-threshold)<=bound:
            uncertain.append(i)
        if residual>threshold:
            if not spans or spans[-1][1]!=i:
                spans.append([i,i+1])
            else:
                spans[-1][1]=i+1
    return dict(intervals=len(samples)-1,spans_s=[[samples[i][0],samples[j][0]] for i,j in spans],
                uncertain_intervals=uncertain,margin_m_s2=margin,threshold_m_s2=threshold,
                historical_calibration=False)

def compare(rows,burns):
    if len(rows["spans_s"])!=4 or len(burns)!=2 or rows["uncertain_intervals"]:
        raise ValueError("Ambiguous motion or missing burn")
    result=[]
    for (start,end),burn in zip(rows["spans_s"][2:],burns):
        first=burn["start"]["seconds"]
        cutoff=burn["cutoffs"][0]["seconds"]
        if not first<start<cutoff<end:
            raise ValueError("Command chronology inconsistent with motion")
        result.append(dict(onset_lag_s=start-first,decay_lag_s=end-cutoff))
    return result
