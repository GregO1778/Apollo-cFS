"""Independent checks on coupled escape transient records. No recovery credit."""
import json,math
from escape_transient_capture import BASE,FIELDS,ROW,config,sha,sources
from escape_numerical_resolution import assess
from escape_crew_margin import diagnose


def require(ok,reason):
    if not ok:raise ValueError(reason)


def records(path):
    with path.open('rb') as f:
        while block:=f.read(ROW.size*4096):
            require(len(block)%ROW.size==0,'Incomplete substep')
            yield from ROW.iter_unpack(block)


def timing(plant,c):
    e=plant['escape']
    events=e['events']
    require(e['configuration']==c,'Configuration changed')
    latch=plant['eds_rates']['events'][0]
    require(latch['event']=='rate_abort_contact_latched' and latch['axes']==['pitch']
            and abs(latch['seconds']-17.2)<1e-7,'EDS pitch vote')
    require([x['event'] for x in events]==['eds_escape_request','cm_tower_release'],'Release ordering')
    release=e['release_seconds']
    require(abs(events[0]['seconds']-17.22)<1e-7 and abs(events[1]['seconds']-release)<1e-7,'Request clock')
    can=e['canard']
    deployment=can['deployed_at']
    require(can['events']==[dict(seconds=deployment,event='canards_deployed')],'Canard event')
    for system,start,finish,settings in [(e,17.22,release,c),(can,release+11,deployment,c['canard'])]:
        for channel in ('1','2'):
            row=system['power']['channels'][channel]
            require(abs(row['commanded_at']-start)<1e-7 and abs(row['fired_at']-finish)<1e-7
                    and abs(finish-start-settings['circuits'][channel]['delay_s'])<1e-7,'Contact timing')
    j=e['tower_jettison']
    require(not j['requested'] and not j['released'] and not j['events'] and
            j['simulated_crew_qualification']['qualified_at'] is None,'Unexpected release in inhibited trace')
    return release,deployment


def stream(rows,observed,c,release,deployed,contact):
    h=c['integration_step_s']
    pitch=c['pitch_motor']
    curve=c['thrust_profile']['rows']
    total=sum((b-a)*(u+v)/2 for (a,u),(b,v) in zip(curve,curve[1:]))
    require(pitch['duration_s']==.6 and curve[-1][0]==8.7,'Motor clock')
    full_mass=c['motor_fuel_kg']
    dry=9629-full_mass-pitch['fuel_kg']
    old=release
    prior=(full_mass,pitch['fuel_kg'])
    index=0
    positive=negative=0
    flags={}
    area=0.
    segment=0
    peak=0.
    count=0
    for row in rows:
        require(len(row)==len(FIELDS) and all(map(math.isfinite,row)),'Invalid telemetry')
        t,dt,m,main,pcm,impulse,side,can=row[:8]
        elapsed=t-release
        require(0<dt<=h+1e-10 and 0<t-old<=dt+1e-10 and
                (abs(t-contact)<1e-9 or abs(t-old-dt)<1e-10),'Missing or reversed substep')
        require(abs(math.hypot(*row[14:18])-1)<1e-8,'Attitude norm')
        require(-1e-8<=main<=prior[0]+1e-8 and -1e-8<=pcm<=prior[1]+1e-8 and
                abs(m-dry-main-pcm)<1e-5,'Mass balance')
        prior=main,pcm
        while segment<len(curve)-1 and elapsed>=curve[segment+1][0]:
            (a,u),(b,v)=curve[segment:segment+2]
            area+=(b-a)*(u+v)/2
            segment+=1
        target=area
        if segment<len(curve)-1:
            (a,u),(b,v)=curve[segment:segment+2]
            q=elapsed-a
            target+=q*(u+(v-u)*q/(b-a)/2)
        fraction=min(1.,elapsed/pitch['duration_s'])
        require(abs(target-impulse)<=total*1e-7 and abs(side-pitch['impulse_n_s']*fraction)<=pitch['impulse_n_s']*1e-7,
                'Independent impulse')
        require(abs(main-full_mass*(1-target/total))<1e-5 and abs(pcm-pitch['fuel_kg']*(1-fraction))<1e-6,'Motor depletion')
        for i in range(3):
            first=sum((g['initial_mass_kg']-remaining)*g['center_body_m'][i] for g,remaining in
                      ((c['mass_properties']['grains']['main'],main),(c['mass_properties']['grains']['pitch'],pcm)))
            require(abs(first+m*row[21+i])<1e-5,'Moving center')
        require(can in (0.,1.) and (t>=deployed-1e-7 if can else t<=deployed+1e-7),'Canard contact')
        for key,on in [('pitch',pcm<=1e-9),('main',main<=1e-9),('canard',bool(can))]:
            if on:flags.setdefault(key,t)
            else:require(key not in flags,'Reversed actuator')
        if can:
            positive+=row[24]>0
            negative+=row[24]<0
        peak=max(peak,math.hypot(*row[18:21]))
        while index<len(observed) and observed[index]['seconds']<=t+1e-9:
            s=observed[index]
            require(abs(s['seconds']-t)<1e-9 and tuple(s['position']+s['velocity']+s['attitude']+s['rate'])==row[8:21],
                    'Scheduled observation mismatch')
            index+=1
        old=t
        count+=1
    require(index==len(observed) and count and abs(old-contact)<1e-8 and contact<120,'Terminal coverage')
    for key,due in [('pitch',release+.6),('main',release+8.7),('canard',deployed)]:
        require(key in flags and abs(flags[key]-due)<=h+1e-7,'Transition '+key)
    require(positive and negative,'Signed rate response missing')
    return dict(samples=count,observations=index,peak_rate=peak,positive=positive,negative=negative,
                release=release,contact=contact,transitions=flags)


def check(directory,name):
    protocol=directory/'protocol.json'
    c=config(name,json.loads(protocol.read_bytes()))
    path=directory/(name+'.bin')
    run=json.loads((directory/(name+'.json')).read_bytes())
    require(run['protocol']==sha(protocol) and run['fields']==FIELDS and run['binary']==sha(path),'Capture integrity')
    p=run['plant']
    release,deployed=timing(p,c['escape'])
    impact=next(b['impact']['seconds'] for b in p['released_bodies'] if b['name']=='CM_ESCAPE')
    scheduled=run['rows']
    if abs(scheduled[0]['seconds']-release)<1e-9:
        # A scheduler edge can coincide with physical separation. Validate
        # that observation against the impulse ledger before any integration.
        v=next(x['mechanics']['released'] for x in p['releases'] if x['name']=='CM_ESCAPE')
        for k,source in [('position','position_m'),('velocity','velocity_m_s'),
                         ('attitude','body_to_inertial'),('rate','body_rate_rad_s')]:
            require(scheduled[0][k]==v[source],'Release state mismatch')
        scheduled=scheduled[1:]
    # Validate the captured boundary against its own release ledger first.
    # Refuse model drift before replaying any physical substeps.
    require(run['sources_unchanged'] and run['source_sha256']==sources(),'Model identity')
    result=stream(records(path),scheduled,c['escape'],release,deployed,impact)
    result['release_observations']=len(run['rows'])-len(scheduled)
    mission=diagnose(p)
    require(mission==run['mission'] and mission['evidence_valid'] and not mission['passed'],'Independent crew decision')
    result.update(outcome=mission['status'],hold=mission['longest_verified_hold_s'])
    return result,dict(configuration=c,run=run)

