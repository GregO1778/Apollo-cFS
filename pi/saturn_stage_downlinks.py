"""Independent finite stage radios retained across actual separation.

Engineering-estimate instrumentation/CRC transport, not historical Saturn PCM.
Each battery starts at mission initialization and is never reset on separation.
"""
import copy,math
from saturn_downlink import SaturnDownlink,estimate as radio_estimate

class StageDownlinks:
 def __init__(self,config):
  if not isinstance(config,dict) or not config or set(config)-{'SIC','SII'}:raise ValueError('Explicit lower-stage radio definitions required')
  self.radios={name:SaturnDownlink(c) for name,c in config.items()};self.config=copy.deepcopy(config)
  self.detached={name:False for name in config};self.events=[]
 def advance(self,seconds,plant):
  released={body.name:body for body in plant.bodies}
  for name,radio in self.radios.items():
   body=released.get(name)
   if body is None:
    if not plant.propulsion.stages[name]['attached']:raise ValueError('Released telemetry body missing')
    state=plant.point_state(name+'_dry',[0.,0.,0.]);position=state['position_m'];velocity=state['velocity_m_s'];rates=state['body_rate_rad_s']
   else:
    if not self.detached[name]:
     self.detached[name]=True;self.events.append(dict(stage=name,seconds=seconds,battery_j=radio.battery_j,sequence=radio.sent,event='physical_separation'))
    position=body.position;velocity=body.velocity;rates=body.rigid.rate
    if body.impact is not None:radio.config['powered']=False
   # Unsigned offset binary; resolution and clipping are explicit estimates.
   def quantize(value,scale):return max(0,min(2**24-1,round(value/scale)+2**23))
   row={f'position_{axis}':quantize(value,2.) for axis,value in zip('xyz',position)}
   row.update({f'velocity_{axis}':quantize(value,.01) for axis,value in zip('xyz',velocity)})
   row.update({f'rate_{axis}':quantize(value,1e-5) for axis,value in zip('xyz',rates)})
   row['attached']=int(body is None)
   words={stage:(row if stage==name else {}) for stage in ('SIC','SII','SIVB','IU')}
   radio.advance(seconds,position,words)
 def snapshot(self):return dict(radios={name:radio.snapshot() for name,radio in self.radios.items()},detached=dict(self.detached),events=copy.deepcopy(self.events),flight_calibrated=False,historical_pcm_format=False,provenance='Independent finite batteries included in existing stage dry masses; estimated ideal position/velocity/rate sensors, offset binary quantization and test CRC framing; radios follow released rigid bodies and turn off at impact')

def estimate(radius):
 c=radio_estimate(radius);c['provenance']='Independent lower-stage battery/radio engineering estimate; hardware mass included in stage dry inventory; no flight PCM qualification'
 return {name:copy.deepcopy(c) for name in ('SIC','SII')}
