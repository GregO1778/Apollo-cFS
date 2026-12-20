"""Full-history AS512 mode/PIO telemetry, retaining phase-dependent aliases."""
import hashlib
from original.telemetry import decode,SOURCE
from lvdc_hardware_history import interpret,source_manifest
# GFP_DATA_PACK V.PIOx and V.EOTx in the pinned AS512 listing.
# V.ECKx specifies entry widths, not alignment of the first received
# word. Never infer a sample axis or a physical scale from address alone.
TABLE_CHANNELS={}
for table,name,width,port,eot,line in (
 (1,'gimbal_angle',8,0o404,0o21,3577),
 (2,'emr',2,0o414,0o24,3603),
 (3,'accelerometer',4,0o410,0o30,3632),
 (4,'miscellaneous',2,0o41,0o25,3658)):
 for channel,end in ((port,False),(eot,True)):
  TABLE_CHANNELS[channel]=dict(table=table,group=name,entry_words=width,
     end_marker=end,source_line=line+2*end)

class Decoder:
 def __init__(self):self.identity=hashlib.sha256(SOURCE.read_bytes()).hexdigest();self.marker=None;self.table_words=0;self.table_ends=0;self.fresh=False;self.mode=None;self.sequence=0;self.cycle=0;self.named=0;self.raw=0;self.hardware=0;self.hardware_sources=source_manifest()
 def consume(self,frame):
  if not isinstance(frame,dict) or set(frame)!={'address','value','cycle','sequence'} or any(type(v) is not int or v<0 for v in frame.values()) or frame['sequence']!=self.sequence+1 or frame['cycle']<self.cycle or frame['address']>=1024 or frame['value']>=1<<26:raise ValueError('Invalid, lost or reversed LVDC output')
  self.sequence=frame['sequence'];self.cycle=frame['cycle'];channel=frame['address'];word=frame['value'];base=dict(cycle=self.cycle,sequence=self.sequence,address=channel,raw_word=word)
  if channel&0o177==0o6:
   self.fresh=True;self.mode=(word>>20)&7;return dict(base,kind='telemetry_mode',mode=self.mode)
  command=interpret(channel,word)
  if command is not None:
   self.hardware+=1;return dict(base,mode=self.mode,**command)
  fresh=self.fresh
  self.fresh=False
  if self.mode is None or channel>=0o1000:self.raw+=1;return dict(base,kind='unclassified_output',mode=self.mode)
  if self.mode==2 and channel==0o20 and word==(0o232723270>>1):
   # PHASE_INITIALIZATION lines 2820-2824. Low bit is the assembler parity slot.
   if not fresh or self.marker is not None:raise ValueError("Ambiguous B27 rescale")
   src=SOURCE.with_name("PHASE_INITIALIZATION.lvdc")
   if hashlib.sha256(src.read_bytes()).hexdigest()!="aeb3419b1e955589fd9dd85ea3f14da044420612edaa22f65b8dc843ebd5209d":
    raise ValueError("AS512 position scale source changed")
   self.marker=self.sequence
   return dict(base,kind="position_rescale",mode=2,scale_exponent=27,source_line=2824,seconds=self.cycle*168/2048000)
  if not fresh:
   # A stale mode can select an unrelated field. Without sender evidence keep
   # the actual receiver mode and the interruption explicit.
   self.raw+=1
   return dict(base,kind="interrupted_output",mode=self.mode,sender_verified=False)
  key=(self.mode<<9)|channel
  if key==0o4470 or 0o4474<=key<=0o4570 and key&3==0:return dict(base,kind='sector_dump_word',mode=self.mode)
  rows=decode([(key,word,self.cycle,1)])
  if not rows and fresh and self.mode==3 and channel in TABLE_CHANNELS:
   spec=TABLE_CHANNELS[channel]
   if spec['end_marker']:self.table_ends+=1
   else:self.table_words+=1
   return dict(base,mode=self.mode,kind='table_end' if spec['end_marker'] else 'table_word',
      **spec,units='raw 26-bit word',seconds=self.cycle*168/2048000,phase_scale_selected=False)
  if rows:self.named+=1
  else:self.raw+=1
  return dict(base,kind='telemetry_field' if rows else 'unclassified_output',mode=self.mode,interpretations=rows,phase_scale_selected=False)
 def status(self):return dict(rescale_sequence=self.marker,table_words=self.table_words,table_ends=self.table_ends,last_sequence=self.sequence,last_cycle=self.cycle,mode=self.mode,named_words=self.named,unclassified_words=self.raw,hardware_commands=self.hardware,hardware_sources_sha256=self.hardware_sources)
