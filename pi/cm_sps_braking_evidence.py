"""Independent accounting and continuity audit for original P30/P40 braking."""
import copy,math
from cm_rendezvous_evidence import assess as transfer_assess
from cm_terminal_braking_evidence import verify_contacts
from cm_sps_braking import local_vertical,attitude_error


def assess(run):
    failures=[]
    def need(ok,text):
        if not ok:failures.append(text)
    try:
        b=run['terminal_braking'];p=run['plant'];a=run['intercept'];start=b['handoff_plant'];trim=b['rcs_trim']
        need(run['passed'] is True and b['passed'] is True and all(b['checks'].values()),'Execution checks failed')
        need(start['seconds']==a['seconds']==b['start_seconds'],'SPS handoff clock mismatch')
        need(start['position_m']==a['vehicle_position_m'] and start['velocity_m_s']==a['vehicle_velocity_m_s'],'SPS handoff resets physical state')
        prior=copy.deepcopy(run);prior['plant']=start;prior['transitions']=prior['transitions'][:2]
        # Audit the recorded prefix independently, without importing the later
        # continuation's pass/fail flag. All original transfer gates remain.
        prior['checks'].pop('continuous_crew_braking',None)
        prior['passed']=bool(prior['checks']) and all(v is True for v in prior['checks'].values())
        prior['error']=None
        check=transfer_assess(prior);need(check['passed'],'Prior transfer audit failed: '+str(check['failures']))
        transitions=run['transitions'];need([x['engine_on'] for x in transitions]==[True,False,True,False],'Expected two original SPS burns')
        need(all(x['seconds']<y['seconds'] for x,y in zip(transitions,transitions[1:])) and transitions[2]['seconds']>start['seconds'],'Invalid SPS sequence')
        attitudes=b['attitude_verification']
        need(len(attitudes)>=2 and attitudes[-1]['seconds']<transitions[2]['seconds'],'Physical attitude verification missing before ignition')
        for row in attitudes:
            angle=attitude_error(row['registers'],row['body_to_inertial'],row['stable_to_inertial'])
            need(math.isfinite(angle) and abs(angle-row['error_deg'])<1e-8,'Recorded physical attitude error mismatch')
        need(attitudes[-1]['error_deg']<1. and attitudes[-1]['rate_deg_s']<.1,'Physical attitude not settled before ignition')
        load=b['original_state_load'];need(load['passed'] and load['actual']==load['expected'] and load['update_request_cleared'],'Original future-state load incomplete')
        lv=local_vertical(b['ground_prediction']['position_m'],b['ground_prediction']['velocity_m_s'],b['target_delta_inertial_m_s'])
        need(lv==b['target_delta_local_vertical_m_s'] and [round(x/.03048) for x in lv]==b['display_counts'],'P30 frame or display encoding mismatch')
        rb=b['original_target_readback']
        need(abs(rb['tig_agc_s']-round(b['ignition_agc_seconds']*100)/100)<.011 and all(abs(x-y*.03048)<.0002 for x,y in zip(rb['delta_local_vertical_m_s'],b['display_counts'])),'Original P30 target readback mismatch')
        d=b['original_cutoff_state']['dsky'];need(d['program']=='40' and d['noun']=='40' and abs(int(d['registers'][1])*.03048)<1.,'Original SPS cutoff residual failed')
        peak=b['peak_powered_rate_rad_s']
        need(math.isfinite(peak) and peak<math.radians(1.),'Second-burn powered rate exceeds 1 degree/s')
        samples=b['powered_samples']
        need(bool(samples),'Missing coupled powered-rate samples')
        measured=max(math.hypot(*r['rate_rad_s']) for r in samples)
        need(all(len(r['rate_rad_s'])==3 and all(math.isfinite(x) for x in r['rate_rad_s']) for r in samples)
             and math.isfinite(measured) and abs(measured-peak)<1e-12,'Powered-rate maximum disagrees with samples')
        need(abs(samples[0]['seconds']-transitions[2]['seconds'])<1e-5
             and abs(samples[-1]['seconds']+.02-transitions[3]['seconds'])<1e-5
             and all(abs(y['seconds']-x['seconds']-.02)<1e-5 for x,y in zip(samples,samples[1:])),
             'Powered-rate samples do not cover every coupled boundary')
        delivered=int(d['registers'][2])*.03048
        need(abs(delivered-math.hypot(*(x*.03048 for x in b['display_counts'])))<1.,'Second-burn delivered delta-V mismatch')
        need(p['seconds']==b['end_seconds']==trim['end_seconds'] and trim['start_seconds']>transitions[3]['seconds'],'Final trim chronology failed')
        speed=math.dist(p['velocity_m_s'],trim['final_target']['velocity_m_s'])
        need(math.isfinite(speed) and speed<.5 and abs(speed-trim['final_relative_speed_m_s'])<1e-7,'Final velocity match failed')
        need(trim['passed'] and not trim['error'] and len(trim['rows'])>=5 and all(x['channel31']==0o37777 for x in trim['rows'][-5:]),'Trim settling failed')
        need(verify_contacts(trim['rows']),'Trim contact or neutral-coast sequence does not match declared policy')
        need(p['rcs']['fuel_kg']>=50 and min(p['sps']['fuel_kg'],p['sps']['oxidizer_kg'])>100 and not p['sps']['command'] and not p['fault'],'Final reserve or vehicle health failed')
        spent=(p['sps']['burned_kg']-start['sps']['burned_kg'])+(p['rcs']['burned_kg']-start['rcs']['burned_kg'])
        need(abs(start['mass_kg']-p['mass_kg']-spent)<1e-6,'Physical mass accounting failed')
        need(b['historical_validation'] is False and b['complete_rendezvous'] is False,'Qualification overstated')
    except (KeyError,TypeError,ValueError,IndexError,OverflowError) as exc:failures.append('Invalid evidence: '+str(exc))
    return dict(passed=not failures,failures=failures,complete_rendezvous=False,historical_validation=False)

if __name__=='__main__':
    import argparse,json,hashlib
    from pathlib import Path
    p=argparse.ArgumentParser();p.add_argument('input',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    raw=a.input.read_bytes();r=assess(json.loads(raw));r['input_sha256']=hashlib.sha256(raw).hexdigest()
    a.output.write_text(json.dumps(r,indent=2)+'\n',encoding='utf-8');print(json.dumps(r));raise SystemExit(not r['passed'])
