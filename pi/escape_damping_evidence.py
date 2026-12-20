"""Independent checks of the declared modal closure and complete crew recovery.

Numerical/engineering qualification only, not recovered Apollo aerodynamics.
"""
import math
from escape_turnaround_evidence import assess as turnaround
from escape_recovery_evidence import assess as recovery

def assess(plant,expected_ratio=.7,require_contact=True):
 errors=[]
 def need(ok,message):
  if not ok:errors.append(message)
 try:
  need(turnaround(plant)['passed'],'Strict unchanged crew qualification failed')
  need(recovery(plant,require_contact=require_contact)['passed'],'Connected physical recovery failed')
  e=plant['escape'];cfg=e['configuration']['canard'];d=e['canard']['whole_vehicle_damping'];j=e['tower_jettison'];obs=j['simulated_crew_qualification']['observations'];limits=j['simulated_crew_qualification']['configuration']
  need(limits['maximum_angle_deg']==5. and limits['maximum_rate_rad_s']==.05 and limits['hold_s']==10.,'Mission crew gate was changed')
  need(cfg['whole_vehicle_damping']['ratio']==expected_ratio,'Damping estimate differs from independent declared value')
  need(d is not None,'Missing actual damping observation')
  if d is not None:
   values=[d['seconds'],d['dynamic_pressure_pa'],d['power_w'],*d['stiffness_nm_rad'],*d['coefficient_nm_s_rad'],*d['rate_rad_s'],*d['torque_body_nm']]
   need(all(type(x) in (int,float) and math.isfinite(x) for x in values),'Nonfinite closure evidence')
   q=d['dynamic_pressure_pa'];need(q>=0,'Negative pressure')
   k=[0.,sum(q*s['drag_area_m2']*abs(s['lever_body_m'][0])*s['normal_body'][2]**2 for s in cfg['surfaces']),sum(q*s['drag_area_m2']*abs(s['lever_body_m'][0])*s['normal_body'][1]**2 for s in cfg['surfaces'])]
   need(math.dist(k,d['stiffness_nm_rad'])<1e-8,'Stiffness differs from declared panel geometry')
   inertia=j['record']['assembly_inertia_kg_m2'];coeff=[2*expected_ratio*math.sqrt(inertia[i][i]*k[i]) for i in range(3)]
   need(math.dist(coeff,d['coefficient_nm_s_rad'])<1e-6,'Damping coefficient differs from actual assembly inertia')
   torque=[-x*y for x,y in zip(coeff,d['rate_rad_s'])];power=sum(x*y for x,y in zip(torque,d['rate_rad_s']))
   need(math.dist(torque,d['torque_body_nm'])<1e-6 and abs(power-d['power_w'])<1e-6 and power<=0,'Closure is not the declared passive torque')
   # The existing crew observer stops after the irrevocable request; its
   # final observation is qualification, not the later firing-delay sample.
   first=j['simulated_crew_qualification']['qualified_at']
   need(first is not None and obs[-1]['seconds']==first and first<=d['seconds']<j['record']['seconds'],'Last damping sample lies outside the qualified-to-separation interval')
   need(d['seconds']<j['record']['seconds'] and e['canard']['attachment']=='ESCAPE_TOWER','Whole-vehicle closure continued beyond tower separation')
 except (KeyError,TypeError,ValueError,IndexError,OverflowError) as exc:errors.append('Incomplete damping/recovery evidence: '+str(exc))
 return dict(passed=not errors,failures=errors,engineering_estimate_ratio=expected_ratio,historical_aerodynamics_qualified=False)

