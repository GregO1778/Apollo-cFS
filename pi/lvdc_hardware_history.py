"""Source-labelled LVDA commands in the original AS512 output stream.

PIO bits 8/9 select the data source, not a different hardware destination.
Decoded commands do not establish that a physical actuator responded.
"""
from pathlib import Path
import hashlib,math
ROOT=Path(__file__).resolve().parent
PINS={'original/programs/AS512/MINOR_LOOP.lvdc': 'e97efe1e2ffbeb4fe1e5d49018d2b6547312da2209990676c32016ca149a8450', 'original/programs/AS512/GFP_DATA_PACK.lvdc': '15fc210d5e7dcb5b22dc25aa9061cebb1d20e71f49d2230960e3887332d8d7bd', 'original/programs/AS512/GFP_EXECUTIVE_CONTROL_PROGRAM.lvdc': 'be2c1f1415aef2d70f4b884b165c8f1017dc6b8a7cbfa4c0567ceeea5a2962dc', 'original/programs/AS512/DISCRETE_OUTPUT_REGISTER_SET-RESET.lvdc': 'c0ee2b5badf7ed575b4687fe5e389a0b12decd5df98b01304046e440000f9285', 'original/programs/AS512/SWITCH_SELECTOR_PROCESSOR.lvdc': '45ef497595829e535bf6fa6bd16801100b47c7e8dd716b0a974646859096e50a', 'original/programs/AS512/EVENTS_PROCESSOR.lvdc': '471401294e688e71600249235b60aebe86d851e56a26f76ff9200c6e0a5f6a65', 'original/vendor/yaLVDC/runOneInstruction.c': 'f096fd4dcfeeed5db4b39c7f6fc9c1ea20fc62c89ac962d9cf661d8182d19e5e', 'original/vendor/yaLVDC/processInterruptsAndIO.c': '8fd12ba7132320de178f318a1eda464d655345bb0553ea7311abdfe00e32b047'}
PINS['original/programs/AS512/DIGITAL_OUTPUT_MULTIPLEXER_TELEMETRY.lvdc']='57480722b71a54102336208c396d51acb0729048b710baae0b2e4fdf4a2477e7'
FUNCTIONS={0o12:'discrete_output_reset',0o16:'discrete_output_set',0o22:'interface_control_set',0o26:'interface_control_reset',0o32:'interrupt_latch_reset',0o36:'switch_selector',0o52:'switch_selector_and_discrete_dom_request',0o62:'switch_selector_timer_load',0o66:'cod_power_and_supply_dom_request',0o72:'interrupt_inhibit_mask',0o76:'minor_loop_timer_load',0o146:'pitch_attitude_error',0o152:'roll_attitude_error',0o156:'yaw_attitude_error',0o172:'ladder_clamp_zero'}

def source_manifest(root=ROOT):
 for name,digest in PINS.items():
  if hashlib.sha256((Path(root)/name).read_bytes()).hexdigest()!=digest:raise ValueError('LVDA hardware definition source changed: '+name)
 return PINS.copy()

def interpret(address,word):
 if type(address) is not int or not 0<=address<0o1000 or type(word) is not int or not 0<=word<1<<26:return None
 port=address&0o177
 if port not in FUNCTIONS:return None
 result=dict(kind='hardware_command',hardware_address=port,function=FUNCTIONS[port],physical_response_verified=False,units='bitmask',physical_units_known=True,word_format='digital command, not measured physical state')
 if port in (0o146,0o152,0o156):
  if word>0x1ff:return dict(result,units=None,physical_units_known=False,invalid_ladder_word=True)
  magnitude=word&255;negative=bool(word&256)
  result.update(units='rad',value=math.radians(.06*(-magnitude if negative else magnitude)),negative_zero=negative and magnitude==0,word_format='nine-bit sign-magnitude attitude-error command',scale_basis='AS512 MINOR_LOOP and GFP_DATA_PACK P.CPL; nominal .06 degree ladder increment')
 elif port in (0o62,0o76):
  result.update(units='timer_counts',count=word&0o17777,tick_seconds=dict(numerator=1008,denominator=2048000),word_format='thirteen-bit timer load; phase and rollover affect elapsed time')
 elif port==0o32:result.update(reset_mask=(word<<1)&((1<<26)-1),master_interrupt_latch_clear=True)
 elif port==0o172:result.update(commanded_attitude_error_rad=[0.,0.,0.],word_format='clamp command; accumulator is not an angle')
 return result
