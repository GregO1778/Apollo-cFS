import unittest
from ags_downlink_history import Decoder as AGS
from lvdc_downlink_history import Decoder as LVDC
from original.telemetry import definitions,signed_word

def emit(d,address,value):return d.consume(dict(sequence=d.sequence+1,cycle=d.cycle+1,address=address,value=value))
class OtherHistoryTests(unittest.TestCase):
 def test_fp8_all_fifty_ids_map_to_source_declarations(self):
  d=AGS();self.assertEqual(d.fields[1]['name'],'RMF');self.assertEqual(d.fields[50]['name'],'VD1Z')
  for identifier in range(1,51):
   emit(d,0o37,identifier<<12);r=emit(d,0o36,0o777777);self.assertEqual(r['field'],d.fields[identifier]);self.assertEqual(r['signed_raw'],-1)
  self.assertEqual(d.status()['telemetry_fields'],50)
 def test_explicit_scale_and_missing_vector_scale_are_distinct(self):
  d=AGS();emit(d,0o37,12<<12);r=emit(d,0o36,1);self.assertEqual(r['scaled_value'],64);self.assertIsNone(r['units'])
  emit(d,0o37,13<<12);r=emit(d,0o36,1);self.assertIsNone(r['scaled_value']);self.assertEqual(r['field']['name'],'RY')
 def test_orphan_unknown_malformed_and_overwritten_id_are_accounted(self):
  d=AGS();self.assertEqual(emit(d,0o36,0)['kind'],'orphan_telemetry_data');emit(d,0o37,1<<12);emit(d,0o37,2<<12);self.assertEqual(d.overwritten_ids,1)
  emit(d,0o36,5);emit(d,0o37,(3<<12)|1);self.assertEqual(emit(d,0o36,9)['kind'],'unknown_telemetry_data')
  emit(d,0o37,51<<12);self.assertEqual(emit(d,0o36,9)['kind'],'unknown_telemetry_data');self.assertEqual(d.unknown,2)
 def test_active_low_engine_contacts_and_initial_observation(self):
  d=AGS();r=emit(d,0o40,0o777777);self.assertTrue(r['initial_observation']);self.assertFalse(r['asserted']['engine_on'])
  r=emit(d,0o40,0o777777&~0o2000);self.assertEqual(r['changes'],dict(engine_on=True));self.assertFalse(r['engine_contact_conflict'])
  r=emit(d,0o40,0o777777&~0o3000);self.assertTrue(r['engine_contact_conflict']);self.assertEqual(r['changes'],dict(engine_off=True))
 def test_deda_nibble_and_raw_analog_are_not_assigned_unknown_units(self):
  d=AGS();self.assertEqual(emit(d,0o27,13<<13)['nibble'],13)
  for channel in (0o33,):
   r=emit(d,channel,0);self.assertEqual(r['kind'],'analog_output_raw');self.assertFalse(r['physical_units_known'])
 def test_attitude_error_commands_preserve_sign_magnitude_and_negative_zero(self):
  d=AGS()
  for channel in (0o30,0o31,0o32):
   for word,expected in ((0,0.),(0o400000,0.),(65536,.13089969),(0o400000|65536,-.13089969),(0o377400,130816*.26179938/131072)):
    r=emit(d,channel,word);self.assertEqual(r['kind'],'attitude_error_command');self.assertTrue(r['physical_units_known']);self.assertEqual(r['units'],'rad');self.assertAlmostEqual(r['value'],expected,places=15);self.assertEqual(r['negative_zero'],word==0o400000)
   r=emit(d,channel,1);self.assertFalse(r['physical_units_known']);self.assertTrue(r['invalid_adapter_low_bits'])
 def test_fdai_commands_have_source_nominal_dimensionless_scale(self):
  d=AGS()
  for channel in range(0o20,0o26):
   for word,expected in ((0,0.),(0o400000,0.),(65536,.5),(0o400000|65536,-.5),(0o377400,511/512)):
    r=emit(d,channel,word);self.assertEqual(r['kind'],'fdai_command');self.assertTrue(r['physical_units_known']);self.assertEqual(r['units'],'dimensionless');self.assertEqual(r['value'],expected);self.assertEqual(r['negative_zero'],word==0o400000)
   r=emit(d,channel,1);self.assertEqual(r['kind'],'analog_output_raw');self.assertFalse(r['physical_units_known']);self.assertTrue(r['invalid_adapter_low_bits'])
 def test_display_selection_is_required_and_reversed_rate_sign_is_preserved(self):
  d=AGS()
  for contacts in (0o777777,0o777771):
   emit(d,0o40,contacts);r=emit(d,0o33,128);self.assertFalse(r['physical_units_known']);self.assertIn('ambiguous',r['unresolved_reason'])
  emit(d,0o40,0o777775);r=emit(d,0o33,131072);self.assertEqual(r['kind'],'altitude_command');self.assertAlmostEqual(r['value'],76864*.3048/2);self.assertAlmostEqual(r['nominal_indicator_value_m'],76840.96*.3048/2)
  emit(d,0o40,0o777773)
  for word,value in ((128,-8*.3048),(0o400000|128,8*.3048),(0,0.),(0o400000,0.)):
   r=emit(d,0o33,word);self.assertEqual(r['kind'],'altitude_rate_command');self.assertAlmostEqual(r['value'],value);self.assertEqual(r['negative_zero'],word==0)
  self.assertFalse(emit(d,0o33,1)['physical_units_known'])
 def test_lateral_velocity_nominal_scale_and_mask(self):
  d=AGS()
  for word,value in ((65536,100*.3048),(0o400000|65536,-100*.3048),(0o400000,0.)):
   r=emit(d,0o34,word);self.assertEqual(r['kind'],'lateral_velocity_command');self.assertAlmostEqual(r['value'],value);self.assertEqual(r['negative_zero'],word==0o400000)
  self.assertFalse(emit(d,0o34,256)['physical_units_known'])
 def test_lvdc_mode_change_full_signed_word_and_aliases(self):
  d=LVDC();self.assertEqual(emit(d,0o10,1)['kind'],'unclassified_output')
  key=next(k for k,v in definitions().items() if any(e['scales'] for e in v) and k&0o177!=6)
  mode=key>>9;channel=key&511;emit(d,0o6,mode<<20);r=emit(d,channel,(1<<26)-1)
  self.assertEqual(r['mode'],mode);self.assertEqual(r['kind'],'telemetry_field');self.assertEqual(len(r['interpretations']),len(definitions()[key]));self.assertFalse(r['phase_scale_selected'])
  for entry in r['interpretations']:
   for x in entry['values']:self.assertEqual(x['value'],-2.**(x['scale']-25))
 def test_lvdc_repeated_values_are_not_collapsed(self):
  d=LVDC();emit(d,6,0);a=emit(d,0o10,1);b=emit(d,0o10,1);self.assertNotEqual(a['cycle'],b['cycle']);self.assertEqual(b['sequence'],a['sequence']+1)
 def test_sector_dump_is_not_mislabeled_scalar(self):
  d=LVDC();emit(d,6,4<<20);r=emit(d,0o470,100);self.assertEqual(r['kind'],'sector_dump_word')
 def test_invalid_stream_is_atomic(self):
  for cls,width in ((AGS,18),(LVDC,26)):
   for bad in (dict(sequence=2,cycle=1,address=1,value=0),dict(sequence=1,cycle=1,address=1024,value=0),dict(sequence=1,cycle=1,address=1,value=1<<width)):
    d=cls();before=d.status()
    with self.assertRaises(ValueError):d.consume(bad)
    self.assertEqual(d.status(),before)
if __name__=='__main__':unittest.main()
