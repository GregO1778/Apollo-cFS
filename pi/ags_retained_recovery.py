"""Original retained-state LM/AGS restart and fresh V47 transfer diagnostic.

Synthetic initialized orbit; physical recovery/alignment is not qualified.
"""
import copy,ctypes
from fractions import Fraction
from ags_qualified_initialization import Session,MATRIX_ADDRESSES
from navigation_link import NavigationLink
from cdu_zero_link import CduZeroLink
from procedure_schedule import tick
from p27_inputs import KEYS
from v47_navigation import assess_transfer
from v47_cfs_acceptance import signed18
from agc_state_units import decode_arithmetic
from v47_orbit_reference import propagate

class RecoverySession(Session):
 def __init__(self,bridge=None):
  super().__init__(bridge);self.link=NavigationLink();self.history=[];self.last_receiver=None;self.zero=None;self.receipt_after_cycle=0
 def begin_navigation_observation(self):
  state=self.bridge.states['AGS']['state'] if self.bridge else self.computers['AGS'].status()
  if state['navigation_initialization']['data_received_flag']&0o400000:raise ValueError('Previous navigation transfer is still unconsumed')
  self.history=[];self.last_receiver=None;self.receipt_after_cycle=state['cycles']
 def pump(self):
  lm_state=self.bridge.states['LM']['state'] if self.bridge else self.computers['LM'].status()
  if self.zero is None:
   self.zero=CduZeroLink();self.zero.assertions=lm_state['cdu_zero_assertions'];self.zero.last_source_cycle=lm_state['cdu_zero_cycle']
  self.zero.deliver(lm_state,Fraction(self.sequence,50),lambda axis:self.command('AGS','ags_packet',axis,0))
  if self.bridge:
   while True:
    p=self.bridge.command('LM','navigation_pop')
    if not p['navigation_available']:break
    self.link.transmit(p['navigation_word'],p['navigation_cycle'])
   def receive(word):
    if not self.bridge.states['AGS']['state']['discrete_inputs']&0o200000:return -2
    self.bridge.command('AGS','ags_packet',0o17,word);return 0
   receiver=self.bridge.states['AGS']['state']['navigation_initialization'];source=self.bridge.states['LM']['state']['pgns_initialization']['ags_transfer_words']
  else:
   lm=self.computers['LM'];ags=self.computers['AGS'];word=ctypes.c_uint();cycle=ctypes.c_ulonglong()
   while True:
    result=lm.lib.cpu_navigation_pop(ctypes.byref(word),ctypes.byref(cycle))
    if result<0:raise ValueError('Navigation capture overflow in recovery')
    if not result:break
    self.link.transmit(word.value,cycle.value)
   receive=lambda word:ags.lib.cpu_port_packet(0o17,word)
   receiver=ags.status()['navigation_initialization'];source=[lm.lib.cpu_memory(4,0o171+i) for i in range(14)]
  from navigation_receipt import append_receipt
  append_receipt(self.history,self.bridge.states['AGS']['state'] if self.bridge else self.computers['AGS'].status(),source,after_cycle=self.receipt_after_cycle)
  self.link.deliver(Fraction(self.sequence,50),receive)
  signature=tuple(receiver[k] for k in ('word_count','data_received_flag','initialize_flag'))
  if signature!=self.last_receiver:self.history.append(dict(at=self.sequence/50,receiver=copy.deepcopy(receiver),source=copy.deepcopy(source)));self.last_receiver=signature
 def advance(self,seconds):
  for _ in range(tick(seconds)):super().advance(.02);self.pump()
 def align_after_reset(self):
  # FP8 EXEC3/EXEC6: a two-second IMU alignment can end before a late
  # one-shot DEDA readback. Observe both entry and automatic exit.
  for contact in (0o757777,0o777777):self.command('AGS','input',5,contact);self.advance(1.1)
  self.command('AGS','deda_buffer',0o400,30000);entered=None;observations=[]
  for _ in range(300):
   self.advance(.02);mode=self.memory(0o400);now=self.sequence/50
   if not observations or observations[-1]['mode']!=mode:observations.append(dict(seconds=now,mode=mode))
   if mode==49152 and entered is None:entered=now
   if mode==0 and entered is not None:
    duration=now-entered
    if abs(duration-2)>.04:raise ValueError('Original alignment duration differs from two seconds')
    return dict(passed=True,observations=observations,duration_seconds=duration,source='FP8 EXEC3/EXEC6, printed pages 56-57')
  raise ValueError('Original FP8 alignment did not enter and complete within six seconds')
 def key(self,key):
  self.command('LM','input',0o15,KEYS[key]);self.advance(.2);self.command('LM','input',0o15,0);self.advance(.1)
 def reset(self,targets):
  from retained_core_evidence import capture,assess
  if not targets or len(set(targets))!=len(targets) or any(n not in ('LM','AGS') for n in targets):raise ValueError('Distinct LM/AGS reset targets required')
  self.pump();before=self.sequence;self.reset_retention=[]
  for name in targets:
   prior=capture(self,name)
   if self.bridge:self.bridge.command(name,'retained_reset')
   else:self.computers[name].command(dict(command='retained_reset'))
   record=dict(computer=name,before=prior,after=capture(self,name));record['assessment']=assess(record);self.reset_retention.append(record)
   if not record['assessment']['passed']:raise ValueError('Original retained-core reset contract failed: '+str(record['assessment']['failures']))
  assert self.sequence==before
  return before

def execute(bridge=None,reset_targets=('LM','AGS')):
 s=RecoverySession(bridge);initial=s.initialize()
 if not initial['passed']:return dict(passed=False,initialization=initial)
 reset_at=s.reset(reset_targets);s.advance(2)
 for key in ('RSET','VERB','3','4','ENTER','VERB','3','7','ENTER','0','0','ENTER'):s.key(key)
 # Clear earlier receiver observations: acceptance must witness a new transfer.
 s.begin_navigation_observation()
 for contact in (0o757777,0o777777):s.command('AGS','input',5,contact);s.advance(1.1)
 s.command('AGS','deda_buffer',0o414,10000);s.advance(3)
 for key in ('VERB','4','7','ENTER'):s.key(key)
 s.advance(3);s.command('LM','input',0o32,0o57777);s.advance(.2);s.command('LM','input',0o32,0o77777);s.advance(60)
 assessment=assess_transfer(dict(passed=True,receiver_history=s.history))
 modes=[];matrix=[];alignment_error=None
 if assessment['passed']:
  try:
   modes.append(s.align_after_reset());s.advance(2)
   matrix=[s.memory(a) for a in MATRIX_ADDRESSES]
  except ValueError as error:alignment_error=str(error)
 alignment=matrix==[65536,0,0,0,65536,0,0,0,65536]
 epoch=signed18(s.memory(0o377))*2+(s.memory(0o353)&0o377777)/65536
 actual=[signed18(s.memory(a))*64*.3048 for a in range(0o340,0o343)]+[signed18(s.memory(a))/16*.3048 for a in range(0o360,0o363)]
 cfg=initial['configuration']['computers']['LM']['states']['LM'];y=propagate(cfg['position_m']+cfg['velocity_m_s'],epoch)
 words=initial['initialization']['final_computers']['LM']['state']['pgns_initialization']['reference_matrix']
 rotation=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
 expected=[sum(rotation[i][j]*y[k+j] for j in range(3)) for k in (0,3) for i in range(3)]
 # Same fixed engineering gravity envelope as the initial synthetic qualification.
 bounds=[512*.3048+.5*.002*epoch**2]*3+[.5*.3048+.002*epoch]*3
 errors=[a-b for a,b in zip(actual,expected)]
 nav=dict(passed=epoch>=0 and all(abs(e)<=b for e,b in zip(errors,bounds)),epoch_seconds=epoch,actual=actual,expected=expected,error=errors,bounds=bounds,omitted_acceleration_bound_m_s2=.002)
 return dict(passed=assessment['passed'] and alignment and nav['passed'],navigation_reference=nav,software_alignment=alignment,alignment_error=alignment_error,transfer_passed=assessment['passed'],matrix=matrix,modes=modes,final_computers=copy.deepcopy(s.bridge.states) if s.bridge else {n:c.status() for n,c in s.computers.items()},initialization=initial,reset_sequence=reset_at,final_sequence=s.sequence,transfer=assessment,receiver_history=s.history,navigation=s.link.snapshot(),physical_alignment_recovered=False,flight_controls_reconnected=False)
