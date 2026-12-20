"""LM RHC electrical encoding from VirtualAGC yaACA3, not a dynamics model."""
from procedure_schedule import validate

def rhc_events(at,roll=0,pitch=0,yaw=0):
 for value in (roll,pitch,yaw):
  if type(value)!=int or not -57<=value<=57:raise ValueError('RHC readings must be integer counts in -57..57')
 word=0o77777
 for value,negative,positive in ((roll,0o40040,0o40020),(yaw,0o40010,0o40004),(pitch,0o40002,0o40001)):
  if value:word &= ~(negative if value<0 else positive)
 events=[dict(at=at,computer='LM',action='input',address=address,value=(~(-value)&0o77777) if value<0 else value) for address,value in ((0o170,roll),(0o166,pitch),(0o167,yaw))]
 # Contact updates execute at the same paused boundary without replacing other owners.
 for bit in (0,1,2,3,4,5,14):
  events.append(dict(at=at,computer='LM',action='input_bit',address=(bit<<9)|0o31,value=(word>>bit)&1))
 return events

# Luminary210 INPUT_OUTPUT_CHANNEL_BIT_DESCRIPTIONS, printed pp. 59-62.
# Listed channels are active-low; spare and internally latched bits are omitted.
LM_CONTACTS={
 'abort_descent':(0o30,1),'engine_armed':(0o30,3),'abort_ascent':(0o30,4),
 'auto_throttle':(0o30,5),'display_inertial':(0o30,6),'rr_cdu_fail':(0o30,7),
 'imu_operating':(0o30,9),'pgns_controls_lm':(0o30,10),'imu_cage':(0o30,11),
 'imu_cdu_fail':(0o30,12),'imu_fail':(0o30,13),'iss_turn_on':(0o30,14),
 'stable_temperature_ok':(0o30,15),
 'pitch_positive':(0o31,1),'pitch_negative':(0o31,2),
 'yaw_positive':(0o31,3),'yaw_negative':(0o31,4),
 'roll_positive':(0o31,5),'roll_negative':(0o31,6),
 'translate_x_positive':(0o31,7),'translate_x_negative':(0o31,8),
 'translate_y_positive':(0o31,9),'translate_y_negative':(0o31,10),
 'translate_z_positive':(0o31,11),'translate_z_negative':(0o31,12),
 'attitude_hold':(0o31,13),'attitude_auto':(0o31,14),'rhc_out_of_detent':(0o31,15),
 'thrusters_2_4_disabled':(0o32,1),'thrusters_5_8_disabled':(0o32,2),
 'thrusters_1_3_disabled':(0o32,3),'thrusters_6_7_disabled':(0o32,4),
 'thrusters_14_16_disabled':(0o32,5),'thrusters_13_15_disabled':(0o32,6),
 'thrusters_9_12_disabled':(0o32,7),'thrusters_10_11_disabled':(0o32,8),
 'descent_gimbals_disabled':(0o32,9),'descent_gimbal_failure':(0o32,10),'proceed':(0o32,14),
 'rr_auto_power':(0o33,2),'rr_range_low_scale':(0o33,3),'rr_data_good':(0o33,4),
 'lr_range_good':(0o33,5),'lr_position_1':(0o33,6),'lr_position_2':(0o33,7),
 'lr_velocity_good':(0o33,8),'lr_range_low_scale':(0o33,9),'block_uplink':(0o33,10)}

def contact_events(at,contacts):
 if not isinstance(contacts,dict) or not contacts or any(k not in LM_CONTACTS or type(v)!=bool for k,v in contacts.items()):
  raise ValueError('Known LM contact names and boolean asserted values required')
 return [dict(at=at,computer='LM',action='input_bit',address=((LM_CONTACTS[k][1]-1)<<9)|LM_CONTACTS[k][0],value=int(not asserted)) for k,asserted in contacts.items()]
