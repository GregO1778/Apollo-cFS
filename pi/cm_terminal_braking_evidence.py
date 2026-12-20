"""Recompute braking endpoint and continuity checks from recorded flight evidence."""
import copy,math
from cm_terminal_braking import braking_input
from cm_rendezvous_evidence import assess as assess_transfer


def verify_contacts(rows):
    settling=False;start=None;count=0
    for row in rows:
        expected=braking_input(row['vehicle_velocity_m_s'],row['target_velocity_m_s'],row['body_to_inertial'])
        if row.get('phase')=='settling':
            if not settling:
                if expected['relative_speed_m_s']>=.1:return False
                start=row['seconds'];settling=True
            if row['channel31']!=0o37777 or abs(row['seconds']-start-count*.2)>1e-5:return False
            count+=1
        elif settling or row['channel31']!=expected['channel31']:return False
    return not settling or count==5


def assess(run):
    failures=[]
    def require(ok,why):
        if not ok:failures.append(why)
    try:
        b=run['terminal_braking'];p=run['plant'];a=run['intercept'];start=b['start_state']
        require(run['passed'] is True and b['passed'] is True and not b['error'],'Flight or braking failed')
        require(start['seconds']==a['seconds']==b['start_seconds'],'Arrival/braking epoch mismatch')
        require(start['position_m']==a['vehicle_position_m'] and start['velocity_m_s']==a['vehicle_velocity_m_s'],'Braking reset arrival state')
        require(p['seconds']==b['end_seconds'] and 0<p['seconds']-start['seconds']<=1201.2,'Braking duration or physical clock mismatch')
        speed=math.dist(p['velocity_m_s'],b['final_target']['velocity_m_s'])
        distance=math.dist(p['position_m'],b['final_target']['position_m'])
        require(math.isfinite(speed) and speed<.5 and abs(speed-b['final_relative_speed_m_s'])<1e-7,'Final relative velocity mismatch or excessive')
        require(math.isfinite(distance) and abs(distance-b['final_range_m'])<1e-7,'Final range mismatch')
        require(p['rcs']['fuel_kg']>=50 and 0<start['fuel_kg']-p['rcs']['fuel_kg'] and abs(start['fuel_kg']-p['rcs']['fuel_kg']-b['fuel_used_kg'])<1e-7,'Reserve or propellant accounting failed')
        rows=b['rows'];require(len(rows)>=5 and all(r['channel31']==0o37777 for r in rows[-5:]),'Missing neutral settling')
        alignment=b.get('attitude_preparation')
        first=start['seconds']
        if alignment is not None:
            require(alignment['passed'] is True and alignment['start_seconds']==start['seconds'],'Invalid original attitude preparation')
            require(all(x['error_deg']<1 and x['rate_deg_s']<.1 for x in alignment['rows'][-5:]) and len(alignment['rows'])>=5,'Attitude preparation not settled')
            from reference_frames import quaternion
            qa=quaternion(alignment['actual_body_to_inertial']);qt=quaternion(alignment['target_body_to_inertial'])
            angle=math.degrees(2*math.acos(min(1.,abs(sum(a*b for a,b in zip(qa,qt))))))
            require(angle<1.,'Recorded final attitude does not match original request')
            require(len(alignment['source_sha256'])==64,'Attitude source identity missing')
            first=alignment['end_seconds']
        require(rows[0]['seconds']==first and all(x['seconds']<y['seconds'] for x,y in zip(rows,rows[1:])),'Input chronology mismatch')
        require(verify_contacts(rows),'Crew contact or neutral-coast sequence differs from declared policy')
        require(p['sps']['command'] is False and p['fault'] is None,'Final vehicle not healthy and quiescent')
        require(b['original_guided_rendezvous'] is False and b['historical_validation'] is False,'Overstated braking qualification')
        require(len(b['source_sha256'])==64 and b['checks']['source_unchanged'] is True,'Braking source identity missing')
        prior=copy.deepcopy(run)
        prior['plant'].update(seconds=start['seconds'],position_m=start['position_m'],velocity_m_s=start['velocity_m_s'])
        prior['checks'].pop('continuous_crew_braking',None)
        prior['passed']=bool(prior['checks']) and all(v is True for v in prior['checks'].values())
        prior['error']=None
        prior_result=assess_transfer(prior)
        require(prior_result['passed'],'Prior transfer audit failed: '+str(prior_result['failures']))
    except (KeyError,ValueError,TypeError,IndexError,OverflowError) as exc:failures.append('Invalid evidence: '+str(exc))
    return dict(passed=not failures,failures=failures,complete_rendezvous=False,historical_validation=False)

if __name__=='__main__':
    import argparse,hashlib,json
    from pathlib import Path
    parser=argparse.ArgumentParser()
    parser.add_argument('input',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();raw=args.input.read_bytes();result=assess(json.loads(raw))
    result['input_sha256']=hashlib.sha256(raw).hexdigest()
    args.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(result));raise SystemExit(not result['passed'])
