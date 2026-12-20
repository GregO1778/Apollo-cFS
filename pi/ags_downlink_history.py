"""FP8 telemetry IDs and active-low output discretes from original source.

Physical units absent from the listing are not inferred. Every telemetry data
word retains its 18-bit raw representation and its original declaration.
"""
import hashlib,re
from decimal import Decimal,ROUND_HALF_UP
from pathlib import Path
ROOT=Path(__file__).resolve().parent
DISCRETES={0:'ripple_carry_inhibit',1:'altitude',2:'altitude_rate',5:'gse4',6:'gse5',7:'gse6',8:'test_mode_failure',9:'engine_off',10:'engine_on'}

def signed(word):return word-(1<<18) if word&(1<<17) else word

class Decoder:
 def __init__(self,root=ROOT):
  path=Path(root)/'original/programs/FP8/FP8.aea';raw=path.read_bytes();self.identity=hashlib.sha256(raw).hexdigest();lines=raw.decode().splitlines();active=False;self.fields={}
  for number,line in enumerate(lines,1):
   if 'START OF TELEMETRY LIST' in line:active=True;continue
   if 'END OF TELEMETRY LIST' in line:break
   if not active:continue
   m=re.match(r'(\w+)\s+DEC\s+(\S+)(?:\s*#(.*))?',line)
   if not m:continue
   label,literal,description=m.groups();scale=re.search(r'B(-?\d+)$',literal);identifier=len(self.fields)+1
   self.fields[identifier]=dict(name=label,declaration=literal,binary_scale=int(scale[1]) if scale else None,source_line=number,description=(description or '').strip())
  if len(self.fields)!=50 or not any(re.match(r'TMCLA\s+CLA\s+0324\b',l) for l in lines):raise ValueError('Pinned FP8 fifty-word telemetry layout required')
  scale=next((re.match(r'4K21\s+DEC\s+([.0-9]+)B2\b',line) for line in lines if line.startswith('4K21')),None)
  if scale is None:raise ValueError('FP8 attitude-error scale declaration required')
  self.error_scale=float(scale[1])
  altitude=re.search(r'^POUTFS\s+DEC\s+([.0-9E]+)B23\b',raw.decode(),re.M)
  lateral=re.search(r'^VY0FS\s+DEC\s+([.0-9]+)B13\b',raw.decode(),re.M)
  if altitude is None or lateral is None:raise ValueError('FP8 display scale declarations required')
  self.altitude_nominal_ft=float(altitude[1])
  # Positive DEC B23 occupies 64 ft per core count. Keep source rounding
  # separate from the nominal dial full scale, never label either calibrated.
  self.altitude_encoded_ft=float((Decimal(altitude[1])/64).quantize(Decimal(1),rounding=ROUND_HALF_UP)*64)
  self.lateral_full_scale_ft_s=float(lateral[1])
  self.sequence=0;self.cycle=0;self.pending=None;self.last_discretes=None;self.completed=0;self.orphans=0;self.overwritten_ids=0;self.unknown=0
 def consume(self,frame):
  if not isinstance(frame,dict) or set(frame)!={'address','value','cycle','sequence'} or any(type(v) is not int or v<0 for v in frame.values()) or frame['sequence']!=self.sequence+1 or frame['cycle']<self.cycle or frame['address']>=1024 or frame['value']>=1<<18:raise ValueError('Invalid, lost or reversed AGS output')
  self.sequence=frame['sequence'];self.cycle=frame['cycle'];channel=frame['address'];word=frame['value']
  base=dict(cycle=self.cycle,sequence=self.sequence,raw_word=word)
  if channel==0o37:
   if self.pending is not None:self.overwritten_ids+=1
   self.pending=dict(id_word=word,identifier=word>>12,cycle=self.cycle,sequence=self.sequence)
   return dict(base,kind='telemetry_id',identifier=word>>12,valid=(word&4095)==0 and 1<=word>>12<=50)
  if channel==0o36:
   pending=self.pending;self.pending=None
   if pending is None:self.orphans+=1;return dict(base,kind='orphan_telemetry_data')
   identifier=pending['identifier'];field=self.fields.get(identifier) if not pending['id_word']&4095 else None
   if field is None:self.unknown+=1;return dict(base,kind='unknown_telemetry_data',identification=pending)
   self.completed+=1;b=field['binary_scale']
   return dict(base,kind='telemetry_field',identification=pending,field=field,signed_raw=signed(word),scaled_value=None if b is None else signed(word)*2.**(b-17),units=None,scale_basis='explicit FP8 DEC declaration only' if b is not None else 'not specified on this declaration',physical_units_known=False)
  if channel==0o40:
   active={name:not bool(word&(1<<bit)) for bit,name in DISCRETES.items()}
   changes={name:v for name,v in active.items() if self.last_discretes is None or self.last_discretes[name]!=v};initial=self.last_discretes is None;self.last_discretes=active
   return dict(base,kind='output_discretes',initial_observation=initial,asserted=active,changes=changes,engine_contact_conflict=active['engine_on'] and active['engine_off'])
  if channel==0o27:return dict(base,kind='deda_shift',nibble=(word>>13)&15)
  names={0o20:'sin_theta',0o21:'cos_theta',0o22:'sin_phi',0o23:'cos_phi',0o24:'sin_psi',0o25:'cos_psi',0o30:'error_x',0o31:'error_y',0o32:'error_z',0o33:'altitude_or_rate',0o34:'lateral_velocity'}
  if channel in (0o30,0o31,0o32):
   # EROUT saves MS separately then adds the absolute scaled magnitude. These
   # analog outputs are sign-magnitude, not ordinary AEA two's complement.
   if word&255:return dict(base,kind='analog_output_raw',signal=names[channel],units=None,physical_units_known=False,invalid_adapter_low_bits=True)
   magnitude=word&0o377777;negative=bool(word&0o400000)
   return dict(base,kind='attitude_error_command',signal=names[channel],
               value=(-magnitude if negative else magnitude)*self.error_scale/131072,
               units='rad',physical_units_known=True,negative_zero=negative and magnitude==0,
               representation='18-bit sign-magnitude, low eight bits suppressed',
               scale_basis='FP8 EROUT/4K21 nominal command scale; not measured vehicle attitude',
               nominal_scale_rad=self.error_scale)
  if 0o20<=channel<=0o25:
   # FP8 FDAIL converts B1 direction cosines to signed-magnitude B0,
   # rounds and saturates; yaAGS suppresses eight low adapter bits.
   # These are display commands, not independent attitude measurements.
   if word&255:return dict(base,kind='analog_output_raw',signal=names[channel],units=None,physical_units_known=False,invalid_adapter_low_bits=True)
   magnitude=word&0o377777;negative=bool(word&0o400000)
   return dict(base,kind='fdai_command',signal=names[channel],
               source_quantity=('sin_alpha','cos_alpha','sin_beta','cos_beta','sin_gamma','cos_gamma')[channel-0o20],
               value=(-magnitude if negative else magnitude)/131072,
               units='dimensionless',physical_units_known=True,negative_zero=negative and magnitude==0,
               representation='18-bit sign-magnitude, low eight bits suppressed',
               scale_basis='FP8 FDAI/FDAIL nominal display command; held angles near the source singularity are not fresh vehicle-attitude observations')
  if channel==0o34:
   if word&511:return dict(base,kind='analog_output_raw',signal=names[channel],units=None,physical_units_known=False,invalid_adapter_low_bits=True)
   magnitude=word&0o377777;negative=bool(word&0o400000)
   return dict(base,kind='lateral_velocity_command',signal=names[channel],value=(-magnitude if negative else magnitude)*self.lateral_full_scale_ft_s*.3048/131072,units='m/s',physical_units_known=True,negative_zero=negative and magnitude==0,representation='18-bit sign-magnitude, low nine bits suppressed',scale_basis='FP8 DSP2CP/VY0FS nominal display command; not independently measured velocity')
  if channel==0o33:
   if word&7:return dict(base,kind='analog_output_raw',signal=names[channel],units=None,physical_units_known=False,invalid_adapter_low_bits=True)
   selected=None if self.last_discretes is None else {k:self.last_discretes[k] for k in ('altitude','altitude_rate')}
   if selected is None or selected['altitude']==selected['altitude_rate']:
    return dict(base,kind='analog_output_raw',signal=names[channel],units=None,physical_units_known=False,display_select=selected,unresolved_reason='Altitude/rate selection is missing or ambiguous')
   if selected['altitude']:
    return dict(base,kind='altitude_command',signal='altitude',value=word*self.altitude_encoded_ft*.3048/262144,nominal_indicator_value_m=word*self.altitude_nominal_ft*.3048/262144,units='m',physical_units_known=True,display_select=selected,representation='unsigned 18-bit, low three bits suppressed',scale_basis='FP8 DSPLY1/DSPLY3 rounded POUTFS computational scale; nominal indicator scale retained separately; neither is measured calibration')
   magnitude=word&0o377777;negative=not bool(word&0o400000)
   return dict(base,kind='altitude_rate_command',signal='altitude_rate',value=(-magnitude if negative else magnitude)*.3048/16,units='m/s',physical_units_known=True,negative_zero=negative and magnitude==0,display_select=selected,representation='18-bit sign-magnitude with reversed sign (one positive), low three bits suppressed',scale_basis='FP8 DSPLY2 PDOUT B13 display command; not independently measured vertical velocity')
  if channel in names:return dict(base,kind='analog_output_raw',signal=names[channel],units=None,physical_units_known=False)
  self.unknown+=1;return dict(base,kind='unclassified_output',address=channel)
 def status(self):return dict(last_sequence=self.sequence,last_cycle=self.cycle,telemetry_fields=self.completed,orphan_data=self.orphans,overwritten_ids=self.overwritten_ids,pending_id=self.pending,unclassified=self.unknown)
