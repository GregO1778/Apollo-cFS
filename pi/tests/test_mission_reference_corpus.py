import copy,hashlib,json,tempfile,unittest
from datetime import datetime,timedelta,timezone
from decimal import Decimal
from pathlib import Path
from unittest.mock import patch
import mission_reference_corpus as corpus
class MissionCorpusTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):cls.events=corpus.load('event');cls.states=corpus.load('state')
 def test_full_event_timeline_and_scalar_inventory(self):
  self.assertEqual(len(self.events['events']),46);self.assertEqual(len(self.states['states']),29)
  events={x['id']:x for x in self.events['events']}
  self.assertEqual(events['liftoff']['range_seconds'],'0.6');self.assertEqual(events['splashdown']['printed_time'],'301:51:59')
  utc=datetime(1972,12,7,5,33,tzinfo=timezone.utc)+timedelta(seconds=int(events['splashdown']['range_seconds']))
  self.assertEqual(utc.isoformat(),'1972-12-19T19:24:59+00:00')
 def test_existing_checkpoints_agree_at_exact_decimal_precision(self):
  rows={x['id']:x for x in self.states['states']}
  for key,alt,speed in [('pdi','16112.4','1691.73144'),('ascent_insertion','14816.0','1689.29304'),('lunar_docking','112231.2','1628.15016')]:
   self.assertEqual(Decimal(rows[key]['si']['altitude_m']),Decimal(alt));self.assertEqual(Decimal(rows[key]['si']['speed_m_s']),Decimal(speed))
  self.assertEqual(rows['spacecraft_ejection']['original']['altitude_nmi'],'13393.6')
 def test_burn_start_and_cutoff_are_distinct(self):
  events={x['id']:x for x in self.events['events']};states={x['id']:x for x in self.states['states']}
  self.assertEqual(Decimal(states['tli_cutoff']['range_seconds'])-Decimal(events['tli_maneuver_start']['range_seconds']),351)
  self.assertIn('not TLI cutoff',events['tli_maneuver_start']['definition'])
  self.assertIn('not fully inflated canopy',events['main_deployment']['definition'])
 def test_report_epoch_is_not_adjusted(self):
  t=corpus.elapsed_hms('110:09:53');self.assertEqual(t,Decimal(396593));self.assertEqual(corpus.report_range_seconds(t,basis='report_range'),t)
  self.assertEqual(corpus.report_range_seconds(t+9600,basis='updated_mission_clock'),t)
 def test_clock_jump_boundaries(self):
  self.assertEqual(corpus.report_range_seconds(233999,basis='updated_mission_clock'),233999)
  self.assertEqual(corpus.report_range_seconds(243600,basis='updated_mission_clock'),234000)
  for t in (234000,240000,243599):
   with self.assertRaises(ValueError):corpus.report_range_seconds(t,basis='updated_mission_clock')
 def test_invalid_clocks_do_not_get_guessed(self):
  for x in ('110:60:00','110:09:60','110:9:53','NaN','-1:00:00',None,True):
   with self.assertRaises(ValueError):corpus.elapsed_hms(x)
  for x in (None,True,'NaN',float('inf')):
   with self.assertRaises(ValueError):corpus.report_range_seconds(x,basis='report_range')
  with self.assertRaises(ValueError):corpus.report_range_seconds(0,basis='GET_unspecified')
 def test_no_fabricated_measurement_accuracy_or_vectors(self):
  self.assertTrue(all(x['measurement_uncertainty_s'] is None for x in self.events['events']))
  self.assertTrue(all(x['measurement_uncertainty'] is None and not x['position_vector_available'] for x in self.states['states']))
  self.assertEqual({x['id'] for x in self.states['issues']},{'TEI_LABEL','LAT_LON_FORMAT','ENTRY_SOURCE_CLASS','EARTH_HEIGHT'})
 def test_holdout_contamination_and_empty_selection_rejected(self):
  self.assertEqual(corpus.independent_ids(['tpi','lunar_docking'],['pdi']),['tpi','lunar_docking'])
  for selected,inputs in [(['pdi'],['pdi']),([],[]),(['pdi','pdi'],[]),(['pdi'],None)]:
   with self.assertRaises(ValueError):corpus.independent_ids(selected,inputs)
 def test_corrupted_catalog_and_source_rejected(self):
  with tempfile.TemporaryDirectory() as directory:
   root=Path(directory);refs=root/'references';refs.mkdir();source=refs/'source.pdf';source.write_bytes(b'independent fixture')
   data=copy.deepcopy(self.events);data['source']['file']='references/source.pdf';data['source']['sha256']=hashlib.sha256(source.read_bytes()).hexdigest()
   path=refs/'apollo17-event-corpus-v1.json';path.write_text(json.dumps(data),encoding='utf-8');digest=hashlib.sha256(path.read_bytes()).hexdigest()
   with patch.object(corpus,'ROOT',root),patch.dict(corpus.CATALOG_HASHES,{'event':digest}):
    self.assertEqual(len(corpus.load('event')['events']),46)
    source.write_bytes(b'changed')
    with self.assertRaises(ValueError):corpus.load('event')
    source.write_bytes(b'independent fixture');path.write_bytes(path.read_bytes()+b' ')
    with self.assertRaises(ValueError):corpus.load('event')
if __name__=='__main__':unittest.main()
