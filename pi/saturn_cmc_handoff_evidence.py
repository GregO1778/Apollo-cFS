"""Independent physical audit of the bounded original Saturn/CMC coast handoff."""
import math

def assess(report):
    errors=[]
    def need(value,message):
        if not value:errors.append(message)
    try:
        need(report['passed'] is True and bool(report['checks']) and all(v is True for v in report['checks'].values()),'Execution gate failed')
        states=[report[k] for k in ('before','controlled','neutral','after')]
        need([s['cm_control']['source'] for s in states]==['LVDC','CMC','CMC','LVDC'],'Control source sequence failed')
        epochs=[s['seconds'] for s in states]
        need(all(math.isfinite(t) for t in epochs) and all(0<b-a<2.001 for a,b in zip(epochs,epochs[1:])),'Continuous bounded control intervals absent')
        releases=[r['name'] for r in states[0]['releases']]
        need([n for n in releases if n in ('SIC','SII_AFT','SII')]==['SIC','SII_AFT','SII'],'Actual ordered staging absent')
        enables=[e for e in report['events'] if e['stage_mask']==0o40000000 and e['address']==0o31 and not e['complemented']]
        need(any(e['cycle']*168/2048000<=epochs[0] for e in enables),'Original IU enable absent before takeover')
        for s in states:
            p=s['propulsion'];st=p['stages']
            need(not s['fault'] and not p['fault'] and not s['cm_control']['receiver']['fault'],'Physical fault present')
            need(not st['SIC']['attached'] and not st['SII']['attached'] and st['SIVB']['attached'] and not any(st['SIVB']['commands']) and max(st['SIVB']['fractions'])<1e-6,'S-IVB attached coast required throughout handoff')
            need(abs(s['mass_properties']['mass']-p['mass_kg'])<1e-6 and p['ullage']['mass_kg']>0,'Finite attached vehicle inventory failed')
            need([r['name'] for r in s['releases']]==releases,'Body release occurred inside control-only handoff')
        b,c,n,z=states
        demand=[x*c['cm_control']['receiver']['configuration']['rate_rad_s_per_count'] for x in c['cm_control']['receiver']['counts']]
        response=[y-x for x,y in zip(b['body']['body_rate_rad_s'],c['body']['body_rate_rad_s'])]
        need(math.hypot(*demand)>0 and sum(x*y for x,y in zip(demand,response))>1e-8,'Physical rate response does not follow CMC demand')
        need(c['propulsion']['ullage']['consumed_mass_kg']>b['propulsion']['ullage']['consumed_mass_kg'],'No APS fuel consumed during CMC interval')
        need(n['cm_control']['receiver']['counts']==[0,0,0] and math.hypot(*n['body']['body_rate_rad_s'])<math.hypot(*c['body']['body_rate_rad_s']),'Neutral command did not reduce body rate')
        contacts=[x for x in report['feedback'] if x.get('source')=='CMC control DIN9']
        need([x['level'] for x in contacts]==[0,1,0] and all(x['port']==0o57 and x['bit']==10 for x in contacts),'LVDC control contacts changed')
        need(epochs[0]<=contacts[1]['seconds']<=epochs[1] and epochs[2]<=contacts[2]['seconds']<=epochs[3],'Control contact timing is disconnected')
    except (KeyError,TypeError,ValueError,IndexError) as exc:errors.append('Incomplete handoff evidence: '+str(exc))
    return dict(passed=not errors,failures=errors,historical_trajectory_validated=False,cmc_navigation_qualified=False)

def compare(native,actual):
    """Lossless JSON-form comparison, including independently checked physics."""
    from evidence_encoding import value
    a,b=value(native),value(actual)
    checks={k:k in b and v==b[k] for k,v in a.items()}
    checks['complete_fields']=a.keys()==b.keys()
    checks['native_physical_audit']=assess(a)['passed']
    checks['cfs_physical_audit']=assess(b)['passed']
    return checks
