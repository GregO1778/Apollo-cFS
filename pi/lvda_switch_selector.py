"""AS-512 logical switch-selector peripheral; not calibrated flight hardware.

Masks are actual 26-bit engine words, not left-justified assembler O notation.
This model must receive every captured output in order. It does not autonomously
attach to an engine or assign physical vehicle functions to selector addresses.
"""
import copy
from collections import deque

PORT=0o36
FEEDBACK_PORT=0o77
SHIFT=11
ADDRESS_MASK=0o377<<SHIFT
STAGE_MASK=0o13400<<SHIFT
NORMAL_MASK=0o13577<<SHIFT
READ=0o200000000
RESET=0o100000000
WORD_MASK=(1<<26)-1

class SwitchSelector:
 def __init__(self,powered_stage_mask,capacity=1024):
  if type(powered_stage_mask) is not int or powered_stage_mask<0 or powered_stage_mask&~STAGE_MASK:raise ValueError('Valid raw powered-stage mask required')
  if type(capacity) is not int or not 1<=capacity<=65536:raise ValueError('Bounded selector event capacity required')
  self.powered=powered_stage_mask;self.capacity=capacity
  self.selected=0;self.address_word=0;self.read_asserted=False;self.feedback_word=0
  self.sequence=0;self.cycle=0;self.events=deque();self.executed=0;self.fault=None
 def consume(self,frame):
  """Consume an ordered wire frame. Any invalid/gapped stream latches a fault."""
  if self.fault:raise ValueError('Selector fault latched: '+self.fault)
  try:
   if not isinstance(frame,dict) or any(type(frame.get(k)) is not int for k in ('sequence','cycle','address','value')):raise ValueError('Integer wire-frame fields required')
   if frame['sequence']!=self.sequence+1 or frame['cycle']<self.cycle or frame['cycle']<0:raise ValueError('Selector output stream has a gap or reversed time')
   if not 0<=frame['address']<=0o777 or not 0<=frame['value']<=WORD_MASK:raise ValueError('Wire address or word outside LVDC width')
   candidate=copy.deepcopy(self)
   candidate._apply(frame)
   candidate.sequence=frame['sequence'];candidate.cycle=frame['cycle']
  except ValueError as error:
   self.fault=str(error);raise
  self.__dict__.update(candidate.__dict__)
  return self.feedback_word
 def _apply(self,frame):
  if frame['address']!=PORT:return
  word=frame['value']
  if word in (0,RESET):
   self.selected=0;self.address_word=0;self.read_asserted=False;self.feedback_word=0
   return
  stages=word&STAGE_MASK
  if word&READ:
   if word&~(READ|STAGE_MASK):raise ValueError('Read command contains address or reserved bits')
   if stages!=(self.selected&self.powered):raise ValueError('Read command does not match powered selected stages')
   if self.read_asserted:return
   if stages:
    if len(self.events)>=self.capacity:raise ValueError('Selector event queue full')
    encoded=(self.address_word&ADDRESS_MASK)>>SHIFT
    complemented=bool(encoded&0o200)
    address=(encoded^0o377 if complemented else encoded)&0o177
    self.events.append(dict(sequence=frame['sequence'],cycle=frame['cycle'],stage_mask=stages,address=address,complemented=complemented))
    self.executed+=1
   self.read_asserted=True
   return
  if word&~(STAGE_MASK|ADDRESS_MASK) or not stages:raise ValueError('Invalid selector stage/address command')
  if self.read_asserted:raise ValueError('Selector address changed while read asserted')
  self.selected=stages;self.address_word=word
  self.feedback_word=((word^ADDRESS_MASK)&ADDRESS_MASK) if stages&self.powered else 0
 def feedback(self,previous):
  """Preserve unrelated PIO 077 bits when delivering address feedback."""
  if self.fault:raise ValueError('Selector fault latched: '+self.fault)
  if type(previous) is not int or not 0<=previous<=WORD_MASK:raise ValueError('Invalid feedback register')
  return (previous&~ADDRESS_MASK)|self.feedback_word
 def drain(self):
  result=list(self.events);self.events.clear();return result
 def snapshot(self):
  return dict(powered_stage_mask=self.powered,selected_stage_mask=self.selected,address_word=self.address_word,feedback_word=self.feedback_word,read_asserted=self.read_asserted,sequence=self.sequence,cycle=self.cycle,executed_commands=self.executed,pending_events=list(self.events),fault=self.fault,flight_calibration_verified=False,model='logical selector handshake; physical relay timing and vehicle functions unimplemented')
