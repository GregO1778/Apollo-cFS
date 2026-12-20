"""Independent supply fault/margin audit; no transient calibration claim."""
from ags_hardware_contact_evidence import assess as hardware_assess

def assess(f):
 errors=list(hardware_assess(f)['failures'])
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  expected={'off','failed','tripped','undervoltage','empty','overcurrent','partial-step-reserve','endpoint-empty'}
  rows=f['power_recovery_checks'];need(len(rows)==16,'Incomplete supply matrix')
  for phase in ('before-power','before-connect'):
   selected=[r for r in rows if r['phase']==phase]
   need(len(selected)==8 and {r['case'] for r in selected}==expected,'Missing or duplicated supply fault')
   for row in selected:
    s=row['supply'];name=row['case'];reserve=s['capacity_ah']-s['used_ah'];interval=.02*row['load_a']/3600
    reasons={'off':s['powered'] is False,'failed':s['failed'] is True,'tripped':s['tripped'] is True,
      'undervoltage':s['voltage_v']<row['minimum_voltage_v'],'empty':reserve<=0,
      'overcurrent':row['load_a']>s['overcurrent_a'],'partial-step-reserve':0<reserve<interval,
      'endpoint-empty':abs(reserve-interval)<1e-12}
    need(reasons[name],'Recorded supply does not exhibit the named fault')
    need(row['sensor_rejected'] is True and row['unchanged'] is True and row['original_before']==row['original_after'],'Fault advanced physical or processor state')
    if phase=='before-power':need(row['gate'] is None and row['reconnect_rejected'] is None and abs(row['seconds']-f['outage'][-1]['seconds'])<1e-8,'Invalid pre-power boundary')
    else:need(row['reconnect_rejected'] is True and row['gate']['passed'] is False and row['seconds']==f['before_connect']['seconds'],'Unsafe reconnect')
 except (KeyError,ValueError,TypeError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,supply_boundary_checks=16,hardware_qualification=False)
