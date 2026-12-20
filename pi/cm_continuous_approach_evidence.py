"""Independent continuity and physical-contact audit of the native approach."""
import copy,math
from cm_sps_braking_evidence import assess as braking_assess
from cm_sps_braking import local_vertical
from kepler_reference import propagate


def assess(run):
    failures=[]
    def need(ok,text):
        if not ok:failures.append(text)
    try:
        a=run['continuation'];p=run['plant'];b=run['terminal_braking'];records=a['records'];start=a['start']
        need(run['passed'] is True and a['passed'] is True and all(a['checks'].values()),'Flight or approach execution failed')
        prefix=copy.deepcopy(run);prefix['plant']=start;prefix['transitions']=prefix['transitions'][:4];prefix['checks'].pop('continuous_approach_docking',None);prefix['passed']=all(prefix['checks'].values());prefix['error']=None
        prior=braking_assess(prefix);need(prior['passed'],'Prior transfer/braking audit failed: '+str(prior['failures']))
        need(start['seconds']==b['end_seconds'] and p==a['end'],'Continuous approach boundary differs from flight state')
        transitions=run['transitions'];need([x['engine_on'] for x in transitions]==[True,False]*4,'Expected four original SPS burns')
        for name,offset in (('departure',4),('arrival_braking',6)):
            maneuver=records[name];need(maneuver['passed'] and all(maneuver['checks'].values()),name+' failed')
            d=maneuver['original_cutoff_state']['dsky'];need(d['program']=='40' and d['noun']=='40' and abs(int(d['registers'][1])*.03048)<1.,name+' cutoff residual failed')
            load=maneuver['original_state_load'];need(load['passed'] and load['actual']==load['expected'] and load['update_request_cleared'],name+' original navigation load invalid')
            readback=maneuver['original_target_readback']
            need(abs(readback['tig_agc_s']-round(maneuver['ignition_agc_seconds']*100)/100)<.011 and all(abs(x-y*.03048)<.0002 for x,y in zip(readback['delta_local_vertical_m_s'],maneuver['display_counts'])),name+' original P30 target readback mismatch')
            samples=maneuver['powered_samples'];peak=max(math.hypot(*r['rate_rad_s']) for r in samples)
            need(all(len(r['rate_rad_s'])==3 and all(math.isfinite(v) for v in r['rate_rad_s']) for r in samples),name+' nonfinite powered sample')
            need(math.isfinite(peak) and peak<math.radians(1.) and abs(peak-maneuver['peak_powered_rate_rad_s'])<1e-12,name+' powered-rate bound failed')
            need(abs(samples[0]['seconds']-transitions[offset]['seconds'])<1e-5 and abs(samples[-1]['seconds']+.02-transitions[offset+1]['seconds'])<1e-5 and all(abs(y['seconds']-x['seconds']-.02)<1e-5 for x,y in zip(samples,samples[1:])),name+' powered samples incomplete')
            lv=local_vertical(maneuver['ground_prediction']['position_m'],maneuver['ground_prediction']['velocity_m_s'],maneuver['target_delta_inertial_m_s'])
            need([round(x/.03048) for x in lv]==maneuver['display_counts'],name+' original maneuver frame differs')
        correction=records['midcourse']
        need(correction['passed'] and correction['end']['seconds']<records['arrival_braking']['start_seconds'],'Correction did not finish before arrival preparation')
        need(len(correction['rows'])>=5 and all(math.hypot(*r['delta_m_s'])<.05 and r['channel31']==0o37777 for r in correction['rows'][-5:]),'Correction failed its five neutral convergence samples')
        handoff=records['target_handoff'];t=handoff['physical'];ref=handoff['reference']
        need(t['seconds']==handoff['seconds']==handoff['cm']['seconds'] and t['position_m']==ref['position_m'] and t['velocity_m_s']==ref['velocity_m_s'],'Target materialization changed reference state')
        original=run['intercept'];config=start['configuration'];radius=math.hypot(*original['target']['position_m']);mu=config['mu_m3_s2']*(1+1.5*config['gravity']['j2']*(config['radius_m']/radius)**2)
        predicted=propagate(original['target']['position_m'],original['target']['velocity_m_s'],handoff['seconds']-original['seconds'],mu)
        need(math.dist(predicted['position_m'],ref['position_m'])<.01 and math.dist(predicted['velocity_m_s'],ref['velocity_m_s'])<.0001,'Target does not continue original reference orbit')
        settled=records['hard_dock_settling']
        need(settled['channel31']==0o37777 and abs(settled['end_seconds']-settled['start_seconds']-10.)<1e-5 and settled['end_seconds']==p['seconds'],'Missing neutral hard-dock settling interval')
        target=a['target'];joint=a['joint'];events=joint['events']
        need(p['seconds']==target['seconds'] and p['seconds']>handoff['seconds']>start['seconds'],'Physical epoch discontinuity')
        need(joint['phase']=='hard_docked' and len(joint['ring_latches'])==12 and all(joint['ring_latches']) and not joint['fault'],'No healthy twelve-latch hard dock')
        need([e['name'] for e in events]==['probe_capture','crew_retract','twelve_ring_latches_engaged'] and all(x['seconds']<y['seconds'] for x,y in zip(events,events[1:])),'Missing or unordered physical docking events')
        need(set(events[0]['contact_checks'])=={'closing','transverse','angular_rate','lateral','axis_alignment','clocking','front_approach'} and all(v is True for v in events[0]['contact_checks'].values()),'Capture outside physical envelope')
        need(abs(math.dist(p['position_m'],target['position_m'])-5.)<.02 and math.dist(p['velocity_m_s'],target['velocity_m_s'])<.01,'Final physical docking geometry or velocity failed')
        need(math.hypot(*joint['last']['internal_moment_residual_nm'])<1e-5,'Joint moment conservation failed')
        need(p['rcs']['fuel_kg']>=50 and min(p['sps']['fuel_kg'],p['sps']['oxidizer_kg'])>100 and not p['sps']['command'] and not p['fault'],'Final inventory or CM health failed')
        spent=(p['rcs']['burned_kg']-start['rcs']['burned_kg'])+(p['sps']['burned_kg']-start['sps']['burned_kg'])
        need(abs(start['mass_kg']-p['mass_kg']-spent)<1e-6,'Continuous CM mass accounting failed')
        if a['active_lm']:
            lm=records['active_lm'];link=lm['link'];state=lm['state']
            need(link['fault'] is None and link['phase']=='ready' and link['cm_cycles']==link['lm_cycles']==run['state']['cycles']==state['cycles'],'Live CM/LM clock or link failure')
            need(abs(link['boundaries']*.02-(p['seconds']-handoff['seconds']))<1e-5,'Shared physical boundary history incomplete')
            need(target['rcs']['burned_kg']>0 and target['rcs']['fuel_kg']>0 and not target['engine_on'],'LM attitude propulsion inactive or invalid')
            need(target['configuration']['central_body']=='earth' and target['gravity']['mu_m3_s2']==config['mu_m3_s2'],'LM central-body mismatch')
            need(state['pgns_initialization']['reference_matrix_valid']==1 and state['dsky']['program']=='00','Original LM initialization or control program invalid')
            from reference_frames import gimbal_angles
            angles=gimbal_angles(target['body_to_inertial'],target['stable_to_inertial'])
            counts=[math.trunc(x/(2*math.pi/32768))%32768 for x in angles]
            need(counts==state['sensors']['cdu'] and max(abs(math.degrees(x)) for x in angles)<1.5,'LM physical alignment or CDU feedback mismatch')
            need(all(len(link['output_sha256'][name])==64 for name in ('CM','LM')),'Missing coupled original output identities')
        else:need(target['rcs']['burned_kg']==0 and not target['fault'],'Passive target developed thrust or failed')
        need(type(a['active_lm']) is bool and a['historical_validation'] is False,'Engineering case overstates qualification')
        rows=a['rows'];need(bool(rows) and all(x['seconds']<y['seconds'] for x,y in zip(rows,rows[1:])),'Terminal evidence chronology failed')
    except (KeyError,TypeError,ValueError,IndexError,ArithmeticError) as exc:failures.append('Invalid approach evidence: '+str(exc))
    return dict(passed=not failures,failures=failures,active_lm=bool(isinstance(run,dict) and (run.get('continuation') or {}).get('active_lm')),historical_validation=False)

if __name__=='__main__':
    import argparse,json,hashlib
    from pathlib import Path
    parser=argparse.ArgumentParser();parser.add_argument('input',type=Path);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();raw=args.input.read_bytes();result=assess(json.loads(raw));result['input_sha256']=hashlib.sha256(raw).hexdigest();args.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result));raise SystemExit(not result['passed'])
