"""IU026 powered command receiver at the decoded LVDA register boundary.

Raw register words are supplied by the caller; no invented 35-bit flight code,
RF decoder, ground authorization, or automatic mission command is provided.
AS512 D.S200 resets via PIO016/012 D.KB12 (runtime bit13). Upstream virtualWire
maps PIO043 mode/data to PIO057 bit3 and asserts interrupt bit21. The source
listing's 27-bit constants are one place left of the emulator's 26-bit words.
"""
import copy,math
COMMANDS={0o26:'enable'}
RESET_PORTS={0o16,0o12}
def reset_strobe(frame):
 """A shared PIO write affects this peripheral only when D.KB12 is set."""
 if frame.get('address') not in RESET_PORTS:return False
 value=frame.get('value')
 if type(value) is not int or not 0<=value<1<<26:raise ValueError('Raw reset output word required')
 return bool(value & (1<<13))

class IuCommandReceiver:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)!={'powered','initial_enabled','failed_enable','shorted_enable','stuck_reset','transfer_s','provenance'}:raise ValueError('Complete decoded command receiver definition required')
  if any(type(c[n]) is not bool for n in ('powered','initial_enabled','failed_enable','shorted_enable','stuck_reset')):raise ValueError('Explicit receiver supplies and contact faults required')
  if c['failed_enable'] and c['shorted_enable']:raise ValueError('Contradictory enable contact faults')
  if type(c['transfer_s']) not in (int,float) or not math.isfinite(c['transfer_s']) or c['transfer_s']<=0:raise ValueError('Positive finite decoded transfer interval required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Receiver source/estimate provenance required')
  self.config=copy.deepcopy(c);self.enabled=c['initial_enabled'];self.reset=False;self.seconds=0.;self.pending=None;self.latched=False;self.inputs=[];self.events=[];self.accepted=0;self.rejected=0
 @property
 def available(self):return self.config['powered'] and (self.config['shorted_enable'] or self.enabled and not self.config['failed_enable']) and not (self.reset or self.config['stuck_reset'])
 def _time(self,t):
  if type(t) not in (int,float) or not math.isfinite(t) or abs(t-self.seconds)>1e-8:raise ValueError('Exact command receiver epoch required')
 def command(self,address,seconds):
  if type(address) is not int or address not in COMMANDS:return False
  self._time(seconds)
  if self.config['powered']:self.enabled=True
  self.events.append(dict(kind='enable',seconds=seconds,available=self.available));return True
 def receive(self,word,mode,seconds,link_good=True):
  self._time(seconds)
  if type(word) is not int or not 0<=word<1<<26 or type(mode) is not bool or type(link_good) is not bool:raise ValueError('Raw 26-bit LVDA word and explicit mode/link state required')
  if not self.available or self.pending is not None or self.latched or not link_good:
   self.rejected+=1;self.events.append(dict(kind='rejected',seconds=seconds));return False
  due=seconds+self.config['transfer_s']
  if not math.isfinite(due):raise ValueError('Receiver deadline overflow')
  self.pending=dict(word=word,mode=mode,due=due,good=True);return True
 def _clear(self):
  if self.latched:
   self.inputs.extend([dict(command='input',port=0o43,value=0,seconds=self.seconds),dict(command='input_bit',port=0o57,bit=3,level=0,seconds=self.seconds),dict(command='interrupt_source',bit=21,level=0,seconds=self.seconds)])
  self.latched=False
  if self.pending is not None:self.rejected+=1;self.pending=None
 def output(self,address,value,seconds):
  if type(address) is not int or address not in RESET_PORTS:return False
  self._time(seconds)
  if type(value) is not int or not 0<=value<1<<26:raise ValueError('Raw reset output word required')
  if value&(1<<13):
   self.reset=address==0o16
   if self.reset:self._clear()
   self.events.append(dict(kind='reset',seconds=seconds,asserted=self.reset))
  return True
 def advance(self,seconds,link_good=True):
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001 or type(link_good) is not bool:raise ValueError('Bounded receiver boundary and Boolean link state required')
  self.seconds=seconds
  if not self.available:self._clear();return
  if self.pending is not None:
   self.pending['good'] &= link_good
   if seconds+1e-12>=self.pending['due']:
    p=self.pending;self.pending=None
    if p['good']:
     self.inputs.extend([dict(command='input',port=0o43,value=p['word'],seconds=p['due']),dict(command='input_bit',port=0o57,bit=3,level=int(p['mode']),seconds=p['due']),dict(command='interrupt_source',bit=21,level=1,seconds=p['due'])]);self.latched=True;self.accepted+=1
    else:self.rejected+=1
 def drain_inputs(self):rows=self.inputs;self.inputs=[];return rows
 def snapshot(self):return dict(seconds=self.seconds,enabled=self.enabled,available=self.available,reset=self.reset,latched=self.latched,pending=copy.deepcopy(self.pending),accepted=self.accepted,rejected=self.rejected,inputs=copy.deepcopy(self.inputs),events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),scope='Decoded LVDA words, powered enable and original reset handshake; RF/baseband decoding and mission command authorization not implemented here')
