"""Original P30/P40 external-delta-V braking, followed by crew RCS trim.

Synthetic perfect ground navigation; original targeting/engine control; no
physical state reset or erasable-memory bypass. Not historical rendezvous.
"""
import copy,hashlib,math
from pathlib import Path
from reference_frames import vector,gimbal_angles
from cm_rendezvous_navigation import predict
from agc_state_units import decode_arithmetic
from agc_p27 import apply_physical_state
from cm_terminal_braking import execute as rcs_brake
from cm_finite_braking_plan import plan as finite_plan


def local_vertical(position,velocity,delta):
    r=vector(position,3,'Position');v=vector(velocity,3,'Velocity');dv=vector(delta,3,'Delta velocity')
    def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
    def unit(a):
        n=math.hypot(*a)
        if n<=1e-12:raise ValueError('Degenerate local-vertical frame')
        return [x/n for x in a]
    normal=unit(cross(r,v));z=[-x for x in unit(r)];y=[-x for x in normal];x=cross(z,normal)
    # Artemis LOMAT: Y=-UNRM, Z=-unit(R), X=Z cross UNRM.
    return [sum(a*b for a,b in zip(axis,dv)) for axis in (x,y,z)]


def time_entry(seconds):
    if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 0<=seconds<100*3600:raise ValueError('Bounded nonnegative ignition clock required')
    ticks=round(seconds*100);hours,remainder=divmod(ticks,360000);minutes,centiseconds=divmod(remainder,6000)
    return 'V25E'+''.join(f'+{x:05d}E' for x in (hours,minutes,centiseconds))


def attitude_error(registers,attitude,stable):
    if len(registers)!=3 or any(len(v)!=6 or v[0] not in '+-' or not v[1:].isdigit() for v in registers):
        raise ValueError('Coherent signed N18 attitude required')
    actual=gimbal_angles(attitude,stable,middle_limit_rad=math.radians(89))
    return max(abs((math.degrees(a)-int(b)/100+180)%360-180) for a,b in zip(actual,registers))


def execute(c,p,advance,keys,wait_display,finish_program,target_at,progress=None,*,planner=None,match_velocity=True,sphere='earth'):
    if sphere not in ('earth','moon'):raise ValueError('Explicit original P27 central body required')
    source=hashlib.sha256(Path(__file__).read_bytes()).hexdigest();start=p.snapshot();epoch=p.seconds
    clock=decode_arithmetic([c.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
    tig=clock+600.;physical_tig=epoch+600.
    config=p.config
    predicted=predict(p.position,p.velocity,600.,config['mu_m3_s2'],config['radius_m'],(config.get('gravity') or {}).get('j2',0.))
    if planner is None:
        plan=finite_plan(predicted['position_m'],predicted['velocity_m_s'],physical_tig,target_at,
                         start['mass_kg'],config['sps']['thrust_n'],config['sps']['isp_s']*9.80665,
                         config['mu_m3_s2'],config['radius_m'],(config.get('gravity') or {}).get('j2',0.))
    else:plan=planner(predicted,physical_tig,start['mass_kg'])
    delta=plan['delta_inertial_m_s']
    lv=local_vertical(predicted['position_m'],predicted['velocity_m_s'],delta)
    counts=[round(x/.03048) for x in lv]
    if any(abs(x)>99999 for x in counts):raise ValueError('P30 decimal delta-V outside display range')
    load=apply_physical_state(c,'CSM',predicted['position_m'],predicted['velocity_m_s'],tig,sphere)
    if not load['passed']:raise ValueError('Original P27 future ignition state load failed')
    keys('V37E30E');wait_display('30','06','33');keys(time_entry(tig));keys('P')
    wait_display('30','06','81');keys('V25E'+''.join(f'{x:+06d}E' for x in counts));keys('P')
    wait_display('30','06','42')
    def read_dp(address,scale):
        return decode_arithmetic([c.lib.cpu_memory(a//0o400,a%0o400) for a in (address,address+1)],scale)
    readback=dict(tig_agc_s=read_dp(0o3412,2**28/100),delta_local_vertical_m_s=[read_dp(a,12800.) for a in (0o3404,0o3406,0o3410)])
    readback['passed']=abs(readback['tig_agc_s']-round(tig*100)/100)<.011 and all(abs(a-b*.03048)<.0002 for a,b in zip(readback['delta_local_vertical_m_s'],counts))
    if progress:progress(dict(name='P30_braking_readback',seconds=p.seconds,**readback))
    if not readback['passed']:raise ValueError('Original P30 target readback disagrees with crew input: '+str(readback))
    keys('P');wait_display('30','16','45');keys('P')
    for _ in range(150):
        if c.status()['dsky']['verb']=='37':break
        advance(.2)
    else:raise ValueError('P30 did not request the execution program')
    advance(1.)
    keys('40E');advance(10.)
    for _ in range(4):keys('P');advance(5.)
    # Observe every coupled 20 ms slice, including key-entry waits and tailoff.
    coupled_advance=advance;powered_samples=[]
    def advance(seconds):
        count=round(seconds/.02)
        if abs(count*.02-seconds)>1e-7:raise ValueError('20 ms braking observation required')
        for _ in range(count):
            coupled_advance(.02)
            if p.sps.command:
                powered_samples.append(dict(seconds=p.seconds,rate_rad_s=p.body.rate[:],
                    tvc=p.sps.tvc.snapshot(),mass_kg=p.snapshot()['mass_kg']))
    accepted=False;requested=False;authorized=False;started=False;stopped=False;events=[];peak_rate=0.;attitude_rows=[]
    for _ in range(4000):
        step=.2 if physical_tig-15<=p.seconds<=physical_tig+40 else 5.
        old=p.sps.command;advance(step);d=c.status()['dsky']
        if old!=p.sps.command:
            events.append(dict(seconds=p.seconds,engine_on=p.sps.command))
            if p.sps.command:started=True
            elif started:stopped=True
        if p.sps.command:peak_rate=max(peak_rate,math.hypot(*p.body.rate))
        if progress and (_%20==0 or p.sps.command):progress(dict(name='P30_braking_flight',seconds=p.seconds,dsky=d,rcs_fuel_kg=p.rcs.fuel,sps_burned_kg=p.sps.burned))
        if d['verb'] in ('06','50') and d['noun']=='18' and not accepted:
            error=attitude_error(d['registers'],p.body.attitude,p.navigation.stable)
            row=dict(seconds=p.seconds,error_deg=error,rate_deg_s=math.degrees(math.hypot(*p.body.rate)),registers=d['registers'][:],body_to_inertial=p.body.attitude[:],stable_to_inertial=p.navigation.stable[:])
            attitude_rows.append(row)
            if progress:progress(dict(name='SPS_braking_attitude',**row))
            if not requested:
                # R60 is not a physical-attitude acknowledgment. Request the
                # same original N18 target through the verified V49 path.
                requested=True
                values=d['registers'][:]
                keys('V37E00E');advance(2.)
                # S41.2 derives RATEINDX from the low two DAPDATR1 bits.
                # Crew option 3 selects the source's 2 deg/s free-flight rate.
                # Restore option 2 before powered flight; acceptance is unchanged.
                for text in ('V48E','V24E11103E11111E','P','P','P'):keys(text)
                # Estimated crew route avoids a large simultaneous roll/pitch
                # maneuver: bring middle to zero, turn inner, turn outer, then
                # restore target middle. All rotations remain original V49.
                current=[round((math.degrees(x)%360)*100)%36000 for x in gimbal_angles(p.body.attitude,p.navigation.stable,middle_limit_rad=math.radians(89))]
                desired=[int(x) for x in values]
                waypoints=[[current[0],current[1],0],[current[0],desired[1],0],[desired[0],desired[1],0],desired]
                for waypoint in waypoints:
                    values=[f'+{x:05d}' for x in waypoint]
                    for text in ('V49E','V25E'+''.join(x+'E' for x in values),'P','P'):keys(text)
                    stable=0
                    while p.seconds<physical_tig-40:
                        advance(1.)
                        error=attitude_error(values,p.body.attitude,p.navigation.stable)
                        rate=math.degrees(math.hypot(*p.body.rate))
                        if progress and round(p.seconds)%20==0:progress(dict(name='SPS_V49_attitude',seconds=p.seconds,error_deg=error,rate_deg_s=rate,target=values))
                        stable=stable+1 if error<1. and rate<.1 else 0
                        if stable>=5:break
                    else:raise ValueError('V49 braking attitude did not settle before ignition preparation deadline')
                    keys('V34E');advance(1.)
                for text in ('V48E','V24E11102E11111E','P','P','P'):keys(text)
                keys('V37E40E');advance(10.)
                for _proceed in range(4):keys('P');advance(5.)
            elif d['verb']=='50' and error<1. and row['rate_deg_s']<.1:keys('E');accepted=True
        if d['verb']=='50' and d['noun']=='25' and d['registers'][0].strip()=='00204':keys('P')
        if d['verb']=='99':
            if not accepted:raise ValueError('Ignition inhibited: physical braking attitude not verified')
            if authorized:raise ValueError('Repeated SPS braking ignition authorization')
            keys('P');authorized=True
        if stopped:break
        if p.seconds>physical_tig+90:raise ValueError('Original SPS braking cutoff not observed')
        if p.rcs.fuel<50 or min(p.sps.fuel,p.sps.oxidizer)<100:raise ValueError('Braking reserve limit reached')
    if not stopped:raise ValueError('Original SPS braking did not complete')
    advance(10.);wait_display('40','16','40');cutoff=c.status();keys('P');wait_display('40','16','85')
    # Complete the normal original program handoff; final velocity matching is
    # observed externally after P00 and performed through original THC inputs.
    finish_program()
    trim=rcs_brake(c,p,advance,target_at,progress) if match_velocity else None
    peak_rate=max((math.hypot(*r['rate_rad_s']) for r in powered_samples),default=0.)
    residual=int(cutoff['dsky']['registers'][1])*.03048
    delivered=int(cutoff['dsky']['registers'][2])*.03048
    checks=dict(original_residual=abs(residual)<1.,delivered_delta=abs(delivered-math.hypot(*(x*.03048 for x in counts)))<1.,
                bounded_powered_rates=peak_rate<math.radians(1.),original_P30_target_readback=readback['passed'],original_P30_load=load['passed'],original_second_burn=started and stopped,
                original_cutoff=cutoff['dsky']['program']=='40' and cutoff['dsky']['noun']=='40',
                sps_reserves=min(p.sps.fuel,p.sps.oxidizer)>100,
                rcs_reserve=p.rcs.fuel>=50,healthy=not p.fault,
                source_unchanged=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()==source)
    checks['final_velocity_match' if match_velocity else 'coast_handoff']=trim['passed'] if match_velocity else c.status()['dsky']['program']=='00' and not p.sps.command
    return dict(mode='sps',passed=all(checks.values()),checks=checks,handoff_plant=start,start_seconds=epoch,end_seconds=p.seconds,
                target_delta_inertial_m_s=delta,target_delta_local_vertical_m_s=lv,display_counts=counts,
                ignition_agc_seconds=tig,ignition_physical_seconds=physical_tig,ground_prediction=predicted,finite_burn_plan=plan,
                original_target_readback=readback,original_state_load=load,original_cutoff_state=cutoff,engine_events=events,rcs_trim=trim,
                cutoff_residual_m_s=residual,delivered_delta_m_s=delivered,peak_powered_rate_rad_s=peak_rate,
                powered_samples=powered_samples,attitude_verification=attitude_rows,source_sha256=source,historical_validation=False,complete_rendezvous=False)
