import copy,unittest
from agc_downlink_history import Definitions
from agc_downlink_quality import inspect

class DownlinkQualityTests(unittest.TestCase):
 def test_saturn_overlay_preserves_raw_pairs_and_gaps(self):
  w=self.words();w[0]=0o77777;w[84]=0o60004;w[20:22]=[123,456]
  q=inspect('Artemis072',w)
  self.assertEqual(q['legacy_unresolved_values'],9)
  self.assertEqual(q['unresolved_fields'][0]['raw_pair'],[123,456])
  for f in q['unresolved_fields']:
   self.assertEqual(f['autopilot'],'saturn');self.assertIsNone(f['value'])
 def test_flag_location_and_program_required(self):
  from agc_downlink_quality import artemis_dap
  w=self.words();w[84]=0o60000
  self.assertIsNone(artemis_dap('Luminary210',[dict(index=84,name='STATE+6')],w))
  self.assertIsNone(artemis_dap('Artemis072',[dict(index=84,name='STATE+4')],w))
 def words(self):return [0o77774,0o77340]+[0]*198
 def test_inactive_is_separate_without_removing_legacy_gaps(self):
  w=self.words();before=w[:];q=inspect('Artemis072',w)
  self.assertGreater(q['statuses']['inactive_dap'],0)
  self.assertEqual(q['legacy_unresolved_values'],q['statuses']['inactive_dap'])
  self.assertEqual(w,before);self.assertFalse(q['physical_decode_complete'])
  self.assertTrue(all(f['value'] is None for f in q['unresolved_fields']))
 def test_both_dap_flags_are_ambiguous_not_inactive(self):
  w=self.words();w[84]=0o60000;q=inspect('Artemis072',w)
  self.assertNotIn('inactive_dap',q['statuses']);self.assertGreater(q['statuses']['ambiguous_dap_mode'],0)
 def test_supported_rcs_and_tvc_scales_remain_decoded(self):
  for mode,dap,flag in ((0o20000,0,0),(0o40000,0o10000,0),(0o40000,0o20000,0o400)):
   w=self.words();w[84]=mode;w[162]=dap;w[87]=flag;q=inspect('Artemis072',w)
   self.assertEqual(q['legacy_unresolved_values'],0);self.assertEqual(q['statuses'],{'decoded':q['field_count']})
 def test_missing_active_tvc_scale_does_not_become_inactive(self):
  w=self.words();w[84]=0o40000;w[162]=0o20000;q=inspect('Artemis072',w)
  self.assertGreater(q['statuses']['missing_active_tvc_scale'],0);self.assertNotIn('inactive_dap',q['statuses'])
 def test_unsupported_tvc_configuration_stays_unresolved(self):
  w=self.words();w[84]=0o40000;q=inspect('Artemis072',w)
  self.assertGreater(q['statuses']['unsupported_active_tvc_configuration'],0)
 def test_unit_partition_preserves_every_unknown_unit(self):
  for p in ('Artemis072','Luminary210'):
   for identifier in Definitions(p).lists:
    w=self.words();w[0]=identifier;q=inspect(p,w)
    self.assertEqual(sum(q['unknown_units_by_encoding'].values()),q['legacy_unspecified_units'])
    self.assertEqual(sum(q['statuses'].values()),q['field_count'])
    self.assertFalse(q['full_mission_validated'])
 def test_dump_unknown_and_invalid_are_not_physical_success(self):
  for w in ([123,0o77340]+[0]*198,[0o1777,0o437]+[0]*258):
   q=inspect('Artemis072',w);self.assertEqual(q['field_count'],0);self.assertFalse(q['physical_decode_complete'])
  for w in (self.words()[:-1],[0o77774,0]+[0]*198):
   with self.assertRaises(ValueError):inspect('Artemis072',w)

class QualityHistoryTests(unittest.TestCase):
 def test_complete_empty_history_is_not_mission_qualification(self):
  import tempfile,json
  from pathlib import Path
  from mission_wire_history import MissionWireHistory,CLOCKS,PROGRAMS
  from agc_downlink_quality import summarize
  with tempfile.TemporaryDirectory() as temp:
   # This empty AGC-only history contains no AGS or LVDC packets.
   defs={n:Definitions(PROGRAMS[n]).identity if n in ('CM','LM') else '3'*64 for n in CLOCKS}
   header=dict(session_id='quality-test',sequence=0,format='apollo-wire-history-v1',sources={n:dict(program=PROGRAMS[n],clock_seconds=list(c),image_sha256='1'*64,engine_sha256='2'*64,definitions_sha256=defs[n]) for n,c in CLOCKS.items()},initial_cycles=dict.fromkeys(CLOCKS,0),initial_writes=dict.fromkeys(CLOCKS,0))
   history=MissionWireHistory(Path(temp),header);history.append(1,dict.fromkeys(CLOCKS,4),{n:[] for n in CLOCKS},dict.fromkeys(CLOCKS,True));history.finish(dict.fromkeys(CLOCKS,0))
   result=summarize(history.path);self.assertEqual(result['computers']['CM']['lists'],0);self.assertFalse(result['physical_decode_complete']);self.assertFalse(result['full_mission_validated'])
   raw=history.path.read_bytes();history.path.write_bytes(raw.replace(b'quality-test',b'changed-test'))
   with self.assertRaises(ValueError):summarize(history.path)

if __name__=='__main__':unittest.main()
