"""Original P62 separation and P63 control of a physical CM bench.

Synthetic circular orbit, ideal catalog optics, source entry PAD subset,
estimated CM mechanics and nominal delayed release. No atmosphere or Earth-return claim.
"""
import argparse,hashlib,json,math
from collections import deque
from cm_synthetic_ephemeris import load as load_ephemeris,gravity as entry_gravity
from gravity_field import GravityField
from pathlib import Path
from original_runtime import Computer
from cm_entry_configuration import configuration,load_entry_parameters
from csm_rcs_vehicle import CsmRcsVehicle
from csm_mass_properties import vehicle as attached_configuration
from csm_separation import CsmSeparation
from cm_star_alignment import procedure
from cm_apparent_stars import apparent,circular_velocity
from cm_entry_initial_state import initial_state
from cm_entry_environment import CmEntryEnvironment,estimated_configuration
from cm_earth_landing import configuration as landing_configuration,verify_source
from lm_star_alignment import assess as assess_alignment
from run_csm_rcs_cfs_acceptance import feedback
from agc_p27 import apply_physical_state
from agc_state_units import decode_arithmetic
from reference_frames import inverse,rotate
from rigid_body import cross,dot
from cm_entry_envelope import assess_hold
from saturn_navigation_acceptance import model_source_identity


def physical_angles(p):
    # Explicit synthetic Earth pole/rotation, independent of AGC memory.
    relative=[a-b for a,b in zip(p.velocity,cross([0.,0.,7.2921151467e-5],p.position))]
    body=rotate(inverse(p.body.attitude),relative)
    unit=lambda v:[x/math.hypot(*v) for x in v]
    wind=unit([-x for x in relative]);ya=unit(cross(p.position,wind));za=unit(cross(wind,ya))
    lift=unit(cross(wind,rotate(p.body.attitude,[0.,1.,0.])))
    return dict(alpha_deg=math.degrees(math.atan2(-body[2],-body[0])),
                beta_deg=math.degrees(math.asin(max(-1.,min(1.,body[1]/math.hypot(*body))))),
                roll_deg=math.degrees(math.atan2(-dot(lift,ya),dot(lift,za))))


def run(computer=None,progress=None,*,entry_flight=False,earth_landing=False,alignment_only=False,pressure_landing=False,disposal_configuration=None):
    if pressure_landing and not earth_landing:raise ValueError('Pressure landing requires Earth landing')
    if earth_landing and not entry_flight:raise ValueError('Earth landing requires atmospheric flight')
    c=computer or Computer('Artemis072');c.command(dict(command='wire_enable'))
    cm=configuration();full=attached_configuration()
    for key in ('mu_m3_s2','radius_m','gravity','position_m','velocity_m_s'):full[key]=cm[key]
    if entry_flight:full['position_m']=[0.,0.,-full['position_m'][2]]
    # Place the continuing IMU at the CM COM before release. The separation
    # component preserves its world location while changing the COM lever.
    total=full['dry_mass_kg']+full['rcs']['fuel_kg']+full['sps']['fuel_kg']+full['sps']['oxidizer_kg']
    retained=cm['dry_mass_kg']+cm['rcs']['fuel_kg']
    full['navigation']['location_body_m']=[3.*(total-retained)/total,0.,0.]
    p=CsmRcsVehicle(full)
    separation=CsmSeparation(cm,distance_m=3.,delay_s=.05,impulse_n_s=300.,
        provenance='Estimated nominal crew circuit: 50 ms pyro delay, 3 m COM separation, 300 N s axial impulse',disposal=disposal_configuration)
    raw=c.advance;trace=[];frames=0;digest=hashlib.sha256()
    before=model_source_identity();settled=[];monitor=False;crew_request=False;checks={}
    history=deque(maxlen=401);navigation_errors=[]
    def advance(seconds,ceil_boundary=False):
        nonlocal frames,p
        count=round(seconds/.02)
        if abs(count*.02-seconds)>1e-7:raise ValueError('20 ms coupling required')
        for _ in range(count):
            start=p.seconds;raw(.02,ceil_boundary=True)
            rows=c.command(dict(command='wire_drain'))['frames'];frames+=len(rows)
            for row in rows:digest.update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode())
            end=c.lib.cpu_cycles();hz=float(c.hz)
            p=separation.propagate(p,rows,end,hz)
            def pulse(counter,kind):
                if c.lib.cpu_pulse(counter,kind):raise ValueError('CM sensor pulse rejected')
            feedback(p,p.seconds-start,pulse)
            impact=p.earth_landing.impact if p.earth_landing else None
            history.append((impact['seconds'] if impact else p.seconds,p.position[:],p.velocity[:]))
            if monitor:
                a=physical_angles(p)
                settled.append([abs(a['alpha_deg']+18.97),abs(a['beta_deg']),abs((a['roll_deg']-180+180)%360-180),math.degrees(math.hypot(*p.body.rate))])
            if impact:break  # No fictitious post-contact sensor integration.
    c.advance=advance
    def keys(seq):
        for k in seq:c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','P':'PRO','R':'RSET'}.get(k,k)))
        advance(2)
    def sample(name):
        d=dict(name=name,seconds=p.seconds,dsky=c.status()['dsky'],rates=p.body.rate[:],
               attitude=p.body.attitude[:],burned=p.rcs.burned,physical_angles=physical_angles(p),
               altitude_m=math.hypot(*p.position)-p.gravity.radius,speed_m_s=math.hypot(*p.velocity))
        if entry_flight:
            def read(address,count):return [c.lib.cpu_memory(a//0o400,a%0o400) for a in range(address,address+count)]
            rn=read(0o1027,6);vn=read(0o1035,6)
            d['navigation_state']=dict(position_m=[decode_arithmetic(rn[i:i+2],2**29) for i in (0,2,4)],
                                       velocity_m_s=[decode_arithmetic(vn[i:i+2],12800.) for i in (0,2,4)],
                                       epoch_s=decode_arithmetic(read(0o1043,2),2**28/100),
                                       raw_RN=rn,raw_VN=vn)
            epoch=d['navigation_state']['epoch_s']
            for left,right in zip(history,list(history)[1:]):
                if left[0]<=epoch<=right[0]:
                    f=(epoch-left[0])/(right[0]-left[0])
                    physical=[[a+f*(b-a) for a,b in zip(left[j],right[j])] for j in (1,2)]
                    errors=[math.dist(physical[0],d['navigation_state']['position_m']),math.dist(physical[1],d['navigation_state']['velocity_m_s'])]
                    d['navigation_errors']=dict(position_m=errors[0],velocity_m_s=errors[1]);navigation_errors.append(errors)
                    d['physical_state_at_navigation_epoch']=dict(position_m=physical[0],velocity_m_s=physical[1])
                    break
            d['clock_seconds']=decode_arithmetic(read(0o24,2),2**28/100)
        trace.append(d)
        if progress:progress(d)
    try:
        optical_setup=None
        if entry_flight:
            pos0=full['position_m'][:];vel0=full['velocity_m_s'][:]
            advance(2);keys('RV37E00E')
            optical_ephemeris=load_ephemeris(c);optical_pad=load_entry_parameters(c)
            epoch=decode_arithmetic([c.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
            optical_state=apply_physical_state(c,'CSM',p.position[:],p.velocity[:],epoch,'earth')
            offset=p.seconds
            proc=procedure(sighting=lambda star,t:apparent(star,circular_velocity(offset+t,pos0,vel0,p.gravity.mu)))
            optical_setup=dict(ephemeris=optical_ephemeris,pad=optical_pad,state_load=optical_state,
                               apparent_observations=True,source='Artemis P51-P53 LOCSAM/CORPLAN; independent circular observer and +X synthetic Sun',
                               historical_observations=False)
        else:proc=procedure()
        t=0
        for event in proc['events']:
            advance(event['at']-t);t=event['at']
            if event['action']=='input':
                if c.lib.cpu_input(event['address'],event['value']):raise ValueError('Crew input rejected')
            elif event['action']=='optics_batch':
                n=event['value']
                for _ in range(abs(n)):
                    if c.lib.cpu_pulse(event['address'],1 if n>=0 else 3):raise ValueError('Optical pulse rejected')
            else:raise ValueError('Unsupported alignment event')
        advance(proc['duration']-t);sample('P51')
        alignment=assess_alignment(dict(passed=True,final_computers={'CM':{'state':c.status()}}),'CM')
        checks['independently_checked_P51']=alignment['passed'] and bool(c.status()['pgns_initialization']['reference_matrix_valid'])
        if entry_flight:checks['independently_checked_P51'] &= alignment['max_reference_error']<2e-5
        if not checks['independently_checked_P51']:raise ValueError('P51 matrix failed optical fixture check')
        if alignment_only:return dict(passed=checks['independently_checked_P51'],checks=checks,alignment=alignment,optical_setup=optical_setup)
        loads=load_entry_parameters(c);sample('entry_parameters')
        initial=None;ephemeris=None
        if entry_flight:
            ephemeris=load_ephemeris(c)
            initial=initial_state(p.gravity.mu,p.gravity.radius)
            p.position=initial['position_m'][:];p.velocity=initial['velocity_m_s'][:];history.clear()
            p.config['gravity']=entry_gravity();p.gravity=GravityField(p.gravity.mu,p.gravity.radius,p.config['gravity'])
            separation.cm['gravity']=entry_gravity()
            p.config['entry_environment']=estimated_configuration()
            p.entry_environment=CmEntryEnvironment(p.config['entry_environment'])
            separation.cm['entry_environment']=estimated_configuration()
            if earth_landing:
                verify_source();separation.cm['earth_landing']=landing_configuration()
                if pressure_landing:
                    from landing_barostat import estimated_configuration as pressure_configuration
                    separation.cm['earth_landing']['barostat']=pressure_configuration()
        now=decode_arithmetic([c.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
        nav=apply_physical_state(c,'CSM',p.position[:],p.velocity[:],now,'earth');sample('state_loaded')
        c.lib.cpu_input(0o31,0o37777)
        keys('V37E62E');advance(10);sample('P62')
        for _ in range(4):
            d=c.status()['dsky']
            if d['noun']=='25' and d['registers'][0].strip()=='00041':
                crew_request=True;separation.command(p);advance(.1)
                if separation.released is None:raise ValueError('Crew acknowledgement precedes physical separation')
            if d['noun']=='61':keys('V25E+00000E+00000E+00001E')
            keys('P');advance(10);sample('crew_proceed')
        if entry_flight:
            seen=set();flight_started=p.seconds
            while p.seconds-flight_started<(4000 if earth_landing else 2400) and (p.earth_landing.impact is None if earth_landing else math.hypot(*p.position)-p.gravity.radius>10000.):
                advance(2.)
                program=c.status()['dsky']['program'];seen.add(program)
                if round(p.seconds-flight_started)%30==0:sample('atmospheric_flight')
            sample('entry_end')
            checks.update(navigation_agrees=bool(navigation_errors) and max(x[0] for x in navigation_errors)<500. and max(x[1] for x in navigation_errors)<5.,
                          ephemeris_loaded=ephemeris['passed'],physical_separation=separation.released is not None,
                          P27_entry_parameters=loads['passed'],original_state_load=nav['passed'],
                          atmospheric_deceleration=p.entry_environment.peak_dynamic_pressure>100.,
                          original_entry_transition='64' in seen,
                          reached_lower_atmosphere=math.hypot(*p.position)-p.gravity.radius<=10000.,
                          finite_propellant=p.rcs.fuel>0.,healthy=p.fault is None,
                          unchanged_sources=all(model_source_identity().get(k)==v for k,v in before.items()))
            if earth_landing:
                impact=p.earth_landing.impact
                checks.update(terminal_water_contact=impact is not None,
                              three_main_sequence=any(e['name']=='main_full_open' for e in p.earth_landing.events),
                              bounded_water_contact=impact is not None and 0<impact['downward_speed_m_s']<10.,
                              conserved_landing_inventory=abs(p.dry+p.rcs.fuel+p.rcs.burned+p.earth_landing.released_mass-5500)<1e-6)
            return dict(passed=all(checks.values()),checks=checks,samples=trace,plant=p.snapshot(),
                        state=c.status(),initialization=initial,ephemeris=ephemeris,programs=sorted(seen),alignment=alignment,
                        optical_setup=optical_setup,
                        navigation_error_maximum=[max(x[i] for x in navigation_errors) for i in (0,1)] if navigation_errors else None,
                        output_frames=frames,output_sha256=digest.hexdigest(),source_sha256=before,
                        separation=separation.record,complete_entry=False,historical_flight_validated=False,
                        scope=('Synthetic original-controlled atmosphere and nominal ELS to terminal preimpact water contact; no water response or historical comparison' if earth_landing else 'Synthetic original-controlled atmosphere integration to 10 km; no parachutes, splashdown or historical comparison'))
        for _ in range(10):advance(30);sample('entry_attitude')
        monitor=True;advance(120);sample('attitude_hold')
        maximum=[max(row[i] for row in settled) for i in range(4)]
        envelope=assess_hold(maximum)
        checks.update(P27_entry_parameters=loads['passed'],original_state_load=nav['passed'],
                      original_separation_request=crew_request,physical_separation=separation.released is not None and p.sps is None,
                      original_P63=c.status()['dsky']['program']=='63',
                      physical_attitude_hold=envelope['attitude_passed'],bounded_rates=envelope['rate_passed'],
                      finite_propellant=0.<p.rcs.burned<90.,mass_conserved=abs(p.rcs.fuel+p.rcs.burned-100.)<1e-7,
                      healthy=p.fault is None,unchanged_sources=before==model_source_identity())
        return dict(passed=all(checks.values()),checks=checks,samples=trace,plant=p.snapshot(),state=c.status(),
                    alignment=alignment,loads=loads,output_frames=frames,output_sha256=digest.hexdigest(),
                    hold_maximum=dict(zip(('alpha_error_deg','beta_error_deg','roll_error_deg','body_rate_deg_s'),maximum)),
                    control_envelope=envelope,source_sha256=before,separation=separation.record,released_SM=separation.released.snapshot() if separation.released else None,
                    scope='Original P62 request, nominal crew CM/SM separation and P63 attitude bench; 120 s hold: 5 degree pitch/yaw engineering bounds, source-derived 8 degree roll envelope and 4 degree-per-second engineering rate bound',
                    complete_entry=False,historical_flight_validated=False,historical_separation_validated=False)
    except Exception as e:
        return dict(passed=False,error=str(e),checks=checks,samples=trace,plant=p.snapshot(),state=c.status())
    finally:c.advance=raw


if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);a.add_argument('--entry-flight',action='store_true');a.add_argument('--earth-landing',action='store_true');a.add_argument('--alignment-only',action='store_true');a.add_argument('--pressure-landing',action='store_true');args=a.parse_args()
    result=run(progress=lambda d:print(json.dumps(d),flush=True),entry_flight=args.entry_flight,earth_landing=args.earth_landing,alignment_only=args.alignment_only,pressure_landing=args.pressure_landing);args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],checks=result.get('checks'),error=result.get('error'),hold_maximum=result.get('hold_maximum'))))
    raise SystemExit(not result['passed'])
