"""Independent completeness/atomicity audit for recovery contact interlocks."""
from ags_sensor_recovery_evidence import assess as recovery_assess
def assess(f):
 errors=list(recovery_assess(f)['failures'])
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  expected={}
  for kind in ('stuck_on','stuck_off'):
   for channel in (5,6):
    for bit in range(1,9):
     mask=[0,0];mask[channel-5]=2**(bit-1);expected[f'{kind}-{channel}-{bit}']=dict(output_faults={kind:mask})
  for mode in ('stuck_auto','stuck_attitude_hold'):expected[mode]=dict(mode_fault=mode)
  for bit in range(1,9):expected[f'crew-{bit}']=dict(crew_channel32=0o77777-2**(bit-1))
  expected['rcs-disabled']=dict(rcs_enabled=False)
  rows=f['hardware_contact_checks'];need(len(rows)==86,'Incomplete contact boundary matrix')
  for phase in ('before-power','before-connect'):
   selected=[x for x in rows if x['phase']==phase];need(len(selected)==43 and {x['case'] for x in selected}==set(expected),'Missing or duplicate contact case')
   for row in selected:
    need(row['fault']==expected[row['case']],'Incorrect injected contact mask')
    need(row['crew_readback']==row['fault'].get('crew_channel32',0o77777) and row['rcs_enabled']==row['fault'].get('rcs_enabled',True),'Crew/actuator availability readback differs from injected fault')
    need(row['sensor_recovery_rejected'] and row['sensor_unchanged'] and row['unchanged'] and row['original_before']==row['original_after'],'Contact fault changed plant or processors')
    if phase=='before-power':need(row['powered'] is False and row['gate'] is None and abs(row['seconds']-f['outage'][-1]['seconds'])<1e-8,'Fault powered the unqualified controller')
    else:need(row['powered'] is True and row['reconnection_rejected'] and not row['gate']['passed'] and row['seconds']==f['before_connect']['seconds'],'Fault authorized control reconnection')
  need(not f['before_connect']['ags_atca']['configuration'].get('output_faults',{}) and f['before_connect']['ags_atca']['configuration'].get('mode_fault','none')=='none','Contact repair not retained')
 except (KeyError,TypeError,ValueError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_qualification=False,boundary_checks=86)
