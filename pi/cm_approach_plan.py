"""Estimated two-impulse Earth rendezvous planning for original P30 crew loads.

Independent J2 propagation, numerical endpoint shooting, finite-burn midpoint
and rocket-duration estimates. Planning only; never assigns vehicle state.
"""
import math
from cm_rendezvous_navigation import predict


def coast(state,seconds,config):
    while seconds>1e-9:
        dt=min(600.,seconds);state=predict(state['position_m'],state['velocity_m_s'],dt,config['mu_m3_s2'],config['radius_m'],(config.get('gravity') or {}).get('j2',0.),step=1.)
        seconds-=dt
    return state


def solve_linear(a,b):
    rows=[list(row)+[v] for row,v in zip(a,b)];n=len(b)
    for i in range(n):
        pivot=max(range(i,n),key=lambda j:abs(rows[j][i]))
        if abs(rows[pivot][i])<1e-12:raise ValueError('Singular rendezvous targeting matrix')
        rows[i],rows[pivot]=rows[pivot],rows[i];scale=rows[i][i];rows[i]=[v/scale for v in rows[i]]
        for j in range(n):
            if j!=i:
                scale=rows[j][i];rows[j]=[x-scale*y for x,y in zip(rows[j],rows[i])]
    return [row[-1] for row in rows]


def transfer(state,epoch,mass,target_at,config,flight_s=1800.,offset_m=1000.):
    if not 900<=flight_s<=3600 or not 100<=offset_m<=2000:raise ValueError('Bounded transfer time and terminal standoff required')
    thrust=config['sps']['thrust_n'];exhaust=config['sps']['isp_s']*9.80665
    def duration(m,dv):return m*exhaust/thrust*(-math.expm1(-math.hypot(*dv)/exhaust))
    def evaluate(x):
        first=x[:3];second=x[3:];d1=duration(mass,first);m2=mass*math.exp(-math.hypot(*first)/exhaust);d2=duration(m2,second)
        if max(d1,d2)>90:raise ValueError('Transfer burn exceeds 90 s planning envelope')
        a=coast(state,d1/2,config);a=dict(position_m=a['position_m'],velocity_m_s=[v+d for v,d in zip(a['velocity_m_s'],first)])
        a=coast(a,flight_s+d2/2-d1/2,config);a=dict(position_m=a['position_m'],velocity_m_s=[v+d for v,d in zip(a['velocity_m_s'],second)])
        a=coast(a,d2/2+20.,config);end=epoch+flight_s+d2+20.;t=target_at(end)
        desired=[t['position_m'][0]-offset_m,*t['position_m'][1:]]
        residual=[v-q for v,q in zip(a['position_m'],desired)]+[v-q for v,q in zip(a['velocity_m_s'],t['velocity_m_s'])]
        return residual,dict(first_delta_m_s=first,second_delta_m_s=second,first_duration_s=d1,second_duration_s=d2,second_ignition_seconds=epoch+flight_s,endpoint_seconds=end,endpoint=a,target=t,offset_m=offset_m,propellant_kg=mass-m2*math.exp(-math.hypot(*second)/exhaust))
    t=target_at(epoch+flight_s);unforced=coast(state,flight_s,config)
    x=[0.]*6
    iterations=[]
    for _ in range(10):
        residual,result=evaluate(x);iterations.append(dict(position_error_m=math.hypot(*residual[:3]),velocity_error_m_s=math.hypot(*residual[3:])))
        if iterations[-1]['position_error_m']<.05 and iterations[-1]['velocity_error_m_s']<.0001:
            return dict(**result,iterations=iterations,assumption='Engineering ground estimate: two midpoint impulses, rocket mass flow, J2 coast, fixed inertial -X 1 km standoff; not original guidance or historical targeting')
        columns=[]
        for i in range(6):
            perturbed=x[:];perturbed[i]+=.01;rr,_=evaluate(perturbed);columns.append([(a-b)/.01 for a,b in zip(rr,residual)])
        change=solve_linear(list(map(list,zip(*columns))),[-v for v in residual]);x=[a+b for a,b in zip(x,change)]
    raise ValueError('Rendezvous shooting failed to converge')
