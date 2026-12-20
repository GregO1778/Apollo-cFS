import copy,math,unittest
from flight_radar import FlightRadar
from terrain_surface import TerrainSurface
from lunar_environment import RADIUS
from test_landing_radar_beams import fixture
from test_terrain_surface import patch
from test_landing_altimeter import config as alt_config
from radar_electronics import RadarElectronics

class LandingPowerTests(unittest.TestCase):
 def make(self,delayed=False):
  beam=fixture();beam['reference_range_m']=100.;beam['tracker']['acquisition_seconds']=.04;beam['altimeter_fm']=alt_config(.04)
  c=dict(landing_beams=beam,target_position_m=[0,0,RADIUS+1000])
  if delayed:c['electronics']=dict(sample_period_s=.08,latency_s=.12,max_age_s=.4,bias_counts={},scale_error={},noise_std_counts={},seed=17,provenance='Declared deterministic latency qualification fixture')
  terrain=patch();terrain['vertices_m']=[[x*10,y*10,z] for x,y,z in terrain['vertices_m']]
  return FlightRadar(c,terrain=TerrainSurface(terrain,[0,0,0]))
 def read(self,r,t):return {s['selection']:s for s in r.readings([0,0,RADIUS+100],[0,0,0],[1,0,0,0],RADIUS,t)}
 def test_short_outage_requires_fresh_tracker_acquisition(self):
  r=self.make()
  for i in range(15):last=self.read(r,i*.02)
  self.assertTrue(all(last[i]['good'] for i in (4,5,6,7)))
  r.landing_powered=False;off=self.read(r,.30)
  self.assertFalse(any(off[i]['good'] for i in (4,5,6,7)));self.assertTrue(off[1]['good'])
  r.landing_powered=True
  for t in (.32,.34):
   values=self.read(r,t);self.assertFalse(any(values[i]['good'] for i in (4,5,6,7)))
  values=self.read(r,.36);self.assertTrue(all(values[i]['good'] for i in (4,5,6,7)))
  values=self.read(r,.38);self.assertFalse(values[7]['good'])
  self.read(r,.40);values=self.read(r,.42);self.assertTrue(values[7]['good'])
 def test_delayed_preoutage_data_cannot_reappear_after_restore(self):
  r=self.make(True)
  for i in range(15):last=self.read(r,i*.02)
  self.assertTrue(all(last[i]['good'] for i in (4,5,6,7)))
  r.landing_powered=False;self.read(r,.30);r.landing_powered=True
  for i in range(16,23):
   values=self.read(r,i*.02);self.assertFalse(any(values[j]['good'] for j in (4,5,6,7)));self.assertTrue(values[1]['good'])
  for i in range(23,32):last=self.read(r,i*.02)
  self.assertTrue(all(last[i]['good'] for i in (4,5,6,7)))
 def test_detachment_keeps_landing_invalid_without_disabling_rr(self):
  r=self.make();r.landing_available=False
  for i in range(20):
   values=self.read(r,i*.02);self.assertFalse(any(values[j]['good'] for j in (4,5,6,7)));self.assertTrue(values[1]['good'])
 def test_invalid_invalidation_is_transactional(self):
  r=self.make(True);self.read(r,0);before=copy.deepcopy(r.electronics.__dict__)
  with self.assertRaises(ValueError):r.electronics.invalidate([1,3])
  self.assertEqual(r.electronics.pending,before['pending']);self.assertEqual(r.electronics.held,before['held'])

if __name__=='__main__':unittest.main(verbosity=2)
