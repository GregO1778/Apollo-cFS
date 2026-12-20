"""Estimated first-order guidance rail, Schmitt thresholds and stable-power delay.

Exact constant-input response within each segment; no battery/capacitor energy
claim. Parameters describe an aggregate regulated-rail response, not LM hardware
calibration. Core loss is a separately declared integrity fault, not inferred
from an ordinary loss of power to magnetic-core memory.
"""
import copy,math
class GuidanceVoltage:
 def __init__(self,c):
  fields={'time_constant_s','dropout_v','recovery_v','stable_s','initial_v','initially_ready','provenance'}
  if not isinstance(c,dict) or set(c)!=fields or type(c['initially_ready']) is not bool or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Complete voltage-response model required')
  for k in fields-{'initially_ready','provenance'}:
   if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or (c[k]<0 if k=='initial_v' else c[k]<=0):raise ValueError('Positive finite voltage-response parameter required')
  if c['dropout_v']>=c['recovery_v'] or c['initially_ready'] and c['initial_v']<c['recovery_v']:raise ValueError('Invalid guidance voltage thresholds or initial readiness')
  self.config=copy.deepcopy(c);self.voltage=c['initial_v'];self.ready=c['initially_ready'];self.stable=c['stable_s'] if self.ready else 0.;self.seconds=0.;self.events=[];self.interrupted=not self.ready
 def advance(self,dt,target):
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.02000001 or type(target) not in (int,float) or not math.isfinite(target) or target<0:raise ValueError('Finite bounded voltage segment required')
  c=self.config;start=self.voltage;end=target+(start-target)*math.exp(-dt/c['time_constant_s']);was=self.ready;self.interrupted=not was
  def crossing(level):return -c['time_constant_s']*math.log((level-target)/(start-target))
  if self.ready and end<=c['dropout_v']:
   when=0. if start<=c['dropout_v'] else crossing(c['dropout_v']);self.ready=False;self.stable=0.;self.interrupted=True;self.events.append(dict(seconds=self.seconds+when,event='dropout'))
  if not was:
   # Integrate the actual interval above the recovery threshold. A falling
   # rail may qualify before crossing recovery_v, then remain qualified in
   # the Schmitt band; checking only the endpoint loses this event.
   begin=0. if start>=c['recovery_v'] else crossing(c['recovery_v']) if end>=c['recovery_v'] else dt
   finish=dt if end>=c['recovery_v'] else crossing(c['recovery_v']) if start>c['recovery_v'] else 0.
   above=max(0.,finish-begin);remaining=c['stable_s']-self.stable
   if above>0 and above+1e-12>=remaining:
    self.ready=True;self.events.append(dict(seconds=self.seconds+begin+max(0.,remaining),event='power_qualified'));self.stable=c['stable_s']
    if end<=c['dropout_v']:
     self.ready=False;self.stable=0.;self.interrupted=True;self.events.append(dict(seconds=self.seconds+crossing(c['dropout_v']),event='dropout'))
   else:self.stable=0. if end<c['recovery_v'] else min(c['stable_s'],self.stable+above)
  self.voltage=end;self.seconds+=dt
 def snapshot(self):return dict(voltage_v=self.voltage,ready=self.ready,stable_seconds=self.stable,seconds=self.seconds,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)

def estimate():return dict(time_constant_s=.04,dropout_v=20.,recovery_v=24.,stable_s=.1,initial_v=28.,initially_ready=True,provenance='Explicit engineering regulated-rail estimate; 40 ms response, 20/24 V hysteresis, 100 ms qualification; not flight calibration')
