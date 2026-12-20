import copy,math,unittest
from terrain_surface import TerrainSurface
from reference_frames import rotate,advance
from lunar_environment import LunarEnvironment,RADIUS
from flight_radar import FlightRadar
from test_landing_gear import vehicle,gear

def patch(slope=0,reflectivity=1):
 vertices=[[x,y,RADIUS+slope*x] for x,y in [(-30,-30),(30,-30),(30,30),(-30,30)]]
 return dict(vertices_m=vertices,triangles=[[0,1,2],[0,2,3]],reflectivity=[reflectivity]*2,minimum_radar_reflectivity=.1,provenance='Analytic synthetic plane; not flight terrain')

class TerrainTests(unittest.TestCase):
 def test_sloped_ray_matches_plane_solution(self):
  t=TerrainSurface(patch(.2),[0,0,0])
  for x in (-10,0,10):
   r=t.ray([x,0,RADIUS+20],[0,0,-2],0)
   self.assertAlmostEqual(r['distance_m'],20-.2*x)
   self.assertAlmostEqual(r['normal'][0],-.2/math.sqrt(1.04))
 def test_nearest_layer_intersection(self):
  c=patch();c['vertices_m'] += [[x,y,z+2] for x,y,z in c['vertices_m']]
  c['triangles'] += [[4,5,6],[4,6,7]];c['reflectivity'] += [1,1]
  self.assertAlmostEqual(TerrainSurface(c,[0,0,0]).ray([1,0,RADIUS+10],[0,0,-1],0)['distance_m'],8)
 def test_rotation_transforms_point_normal_and_velocity(self):
  w=[.01,0,0];q=advance([1,0,0,0],w,2);t=TerrainSurface(patch(.2),w)
  r=t.ray(rotate(q,[10,0,RADIUS+20]),rotate(q,[0,0,-1]),2)
  self.assertAlmostEqual(r['distance_m'],18,places=7)
  c=t.contact(rotate(q,[10,0,RADIUS+2.1]),2)
  self.assertAlmostEqual(c['clearance_m'],.1/math.sqrt(1.04),places=7)
  self.assertGreater(math.hypot(*r['velocity_m_s']),1000)
 def test_coverage_and_degenerate_inputs_fail_explicitly(self):
  t=TerrainSurface(patch(),[0,0,0])
  self.assertIsNone(t.ray([100,0,RADIUS+5],[0,0,-1],0))
  with self.assertRaisesRegex(ValueError,'coverage'):t.contact([100,0,RADIUS+5],0)
  for change in ({'triangles':[[0,0,1]]},{'triangles':[[0,2,1],[0,2,3]]},{'reflectivity':[float('nan'),1]}):
   c=patch();c.update(change)
   with self.assertRaises(ValueError):TerrainSurface(c,[0,0,0])
 def test_contact_force_follows_slope_normal(self):
  e=vehicle();c=copy.deepcopy(e.config);c['terrain']=patch(.01);e=LunarEnvironment(c)
  e.position[2]=RADIUS+2.9
  r=e.landing_gear.forces(e.position,[0,0,0],e.attitude,e.rate,RADIUS,.02,2500,e.terrain,0)
  self.assertGreater(r['force_body_n'][2],0)
  self.assertAlmostEqual(r['force_body_n'][0]/r['force_body_n'][2],-.01,places=8)
 def test_terrain_and_radar_share_object_and_echo(self):
  c=copy.deepcopy(vehicle().config);c['terrain']=patch();e=LunarEnvironment(c)
  self.assertIs(e.radar.terrain,e.terrain)
  readings={s['selection']:s for s in e.radar_samples()}
  self.assertTrue(readings[7]['good'])
  self.assertEqual(e.snapshot()['terrain']['sha256'],e.radar.snapshot()['terrain']['sha256'])
 def test_dark_surface_invalidates_landing_return(self):
  r=FlightRadar({},terrain=TerrainSurface(patch(reflectivity=0),[0,0,0]))
  values=r.readings([0,0,RADIUS+3],[0,0,0],[1,0,0,0],RADIUS,0)
  self.assertFalse(any(s['good'] for s in values))
 def test_com_intersection_is_rejected_without_gear(self):
  c=patch()
  for v in c['vertices_m']:v[2]+=5
  e=LunarEnvironment(dict(altitude_m=3,terrain=c))
  with self.assertRaisesRegex(ValueError,'COM intersects terrain'):e.step(.02,0o777777)
 def test_contact_settles_on_mesh_and_generates_pulses(self):
  c=copy.deepcopy(vehicle().config);c['terrain']=patch();e=LunarEnvironment(c)
  for _ in range(500):e.step(.02,0)
  self.assertLess(abs(e.velocity[2]),.01)
  self.assertGreater(e.pipa[2].total,500)
  self.assertGreater(e.position[2],RADIUS+2)
if __name__=='__main__':unittest.main()
