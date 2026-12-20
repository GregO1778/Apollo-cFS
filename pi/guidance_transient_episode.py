"""Declared sampled bus disturbances during a held-reset physical coast."""
import copy
class Episode:
 def __init__(self,plant,state):
  if plant.flight_services.guidance_voltage is None:raise ValueError('Voltage response required from vehicle initialization')
  self.plant=plant;self.state=state;self.start=plant.elapsed;self.rows=[];self.attempts=[];self.original_v=plant.flight_services.supplies['ascent']['voltage_v'];self.before=plant.flight_services.guidance_voltage.snapshot()
 def before_step(self,i):
  p=self.plant;s=p.flight_services.supplies['ascent']
  if i in (100,110):p.energize_quarantined_supply()
  s=p.flight_services.supplies['ascent']
  if i==104:s['powered']=False
  if i==115:s['voltage_v']=18.
  if i==120:s['voltage_v']=self.original_v
  if i in (100,104,110,115,120,125):
   before=p.snapshot();cycles={n:self.state(n)['cycles'] for n in ('LM','AGS')}
   try:p.restore_quarantined_supply()
   except ValueError:rejected=True
   else:rejected=False
   after=p.snapshot();now={n:self.state(n)['cycles'] for n in cycles}
   self.attempts.append(dict(seconds=p.elapsed,rejected=rejected,unchanged=before==after,cycles_before=cycles,cycles_after=now,rail=p.flight_services.guidance_voltage.snapshot()))
   if not rejected or before!=after or cycles!=now:raise ValueError('Premature transient recovery')
  self.pending=dict(seconds=p.elapsed,supply=copy.deepcopy(s),rail=p.flight_services.guidance_voltage.snapshot())
 def after_step(self):
  self.rows.append(dict(before=self.pending,seconds=self.plant.elapsed,rail=self.plant.flight_services.guidance_voltage.snapshot(),quarantine=copy.deepcopy(self.plant.guidance_quarantine)))
 def result(self):return dict(start=self.start,initial_rail=self.before,rows=self.rows,attempts=self.attempts,engineering_estimate=True)
