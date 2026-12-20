"""Persistent declared supply faults during isolated physical coast.

Engineering maintenance inputs; no cold-core retention or analog transient model.
Fault removal restores only declared field values, never inventory or trajectory.
"""
import copy
KINDS=('failed','tripped','undervoltage','overcurrent')
FIELDS={'failed':'failed','tripped':'tripped','undervoltage':'voltage_v','overcurrent':'overcurrent_a'}
class FaultEpisode:
 @staticmethod
 def validate(kinds):
  if not isinstance(kinds,tuple) or any(type(k) is not str or k not in KINDS for k in kinds) or len(set(kinds))!=len(kinds):raise ValueError('Distinct declared supply fault tuple required')
 def __init__(self,plant,kinds,state):
  self.validate(kinds);self.plant=plant;self.kinds=kinds;self.state=state;self.rows=[];self.repaired=False
  s=plant.flight_services.supplies['ascent'];self.original={FIELDS[k]:s[FIELDS[k]] for k in kinds};self.before=copy.deepcopy(s)
  for k in kinds:
   field=FIELDS[k];s[field]=True if k in ('failed','tripped') else (plant.flight_services.config['minimum_voltage_v']-.01 if k=='undervoltage' else plant.flight_services.config['load_a']/2)
  self.injected=copy.deepcopy(s)
 def attempt(self):
  before=copy.deepcopy(self.plant.snapshot());cycles={n:self.state(n)['cycles'] for n in ('LM','AGS')}
  try:self.plant.restore_quarantined_supply()
  except ValueError:blocked=True
  else:blocked=False
  after=self.plant.snapshot();now={n:self.state(n)['cycles'] for n in cycles}
  row=dict(seconds=self.plant.elapsed,rejected=blocked,unchanged=before==after,cycles_before=cycles,cycles_after=now,supply=copy.deepcopy(self.plant.flight_services.supplies['ascent']),events=copy.deepcopy(self.plant.guidance_quarantine['events']))
  self.rows.append(row)
  if not blocked or before!=after or cycles!=now:raise ValueError('Unsafe restoration during persistent supply fault')
 def repair(self):
  self.pre_repair=copy.deepcopy(self.plant.flight_services.supplies['ascent'])
  self.plant.flight_services.supplies['ascent'].update(self.original)
  self.post_repair=copy.deepcopy(self.plant.flight_services.supplies['ascent']);self.repaired=True
 def result(self):
  if not self.repaired:raise ValueError('Supply episode not repaired')
  return dict(kinds=self.kinds,before=self.before,injected=self.injected,attempts=self.rows,pre_repair=self.pre_repair,post_repair=self.post_repair,restored_fields=self.original,hardware_qualification=False)
