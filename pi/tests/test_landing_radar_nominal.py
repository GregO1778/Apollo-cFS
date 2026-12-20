import math,unittest
from landing_radar_nominal import beam_geometry
from landing_radar_beams import LandingRadarBeams
from landing_altimeter import LandingAltimeter
from test_landing_altimeter import config

class NominalBeamTests(unittest.TestCase):
 def test_altimeter_matches_independent_original_luminary_constants(self):
  for position,expected in [(1,[-.7147168647,-.0731086602,-.6955824372]),(2,[-.9374036070,-.0364014993,-.3463371311])]:
   g=beam_geometry(position)
   for a,b in zip(g['altimeter_direction_navigation'],expected):self.assertAlmostEqual(a,b,places=8)
   for row in g['velocity_directions_navigation']+[g['altimeter_direction_navigation']]:self.assertAlmostEqual(sum(v*v for v in row),1.,places=13)
 def test_source_beam_angles_and_bisector(self):
  for position in (1,2):
   g=beam_geometry(position);beams=g['velocity_directions_navigation'];ax=g['antenna_axes_navigation'][0]
   for d in beams:
    angle=math.degrees(math.acos(-sum(a*b for a,b in zip(d,ax))))
    self.assertLess(abs(angle-(24+33/60)),.001)
   bisector=[a+b for a,b in zip(*beams[:2])];length=math.hypot(*bisector)
   for a,b in zip(bisector,g['altimeter_direction_navigation']):self.assertAlmostEqual(a/length,b,places=13)
 def test_physical_raw_doppler_compensation_has_only_nominal_rounding_residual(self):
  # Independent RF path: two-way phase rates from physical unit rays. The
  # nominal frequencies and printed angles imply ~0.2%, not a factor-of-two.
  for position in (1,2):
   g=beam_geometry(position)
   for velocity in ([150.,-20.,30.],[-150.,20.,-30.],[0.,0.,0.]):
    dot=lambda a,b:sum(x*y for x,y in zip(a,b))
    raw=[dict(data_good=True,frequency_hz=2*10.51e9*dot(velocity,d)/299792458.) for d in g['velocity_directions_navigation']]
    closing=dot(velocity,g['altimeter_direction_navigation'])
    o=LandingAltimeter(config()).update(0,10000.,closing,1.,raw)
    self.assertTrue(o['data_good'])
    physical=2*9.58e9*closing/299792458.
    self.assertLessEqual(abs(o['compensation_hz']-physical),.0021*abs(physical)+1e-10)
    bound=.0021*abs(physical)*299792458.*.007/(2*8e6)
    self.assertLessEqual(abs(o['range_m']-10000.),bound+1e-9)
 def test_bad_position_rejected(self):
  for p in (0,3,True,1.,None):
   with self.assertRaises(ValueError):beam_geometry(p)

if __name__=='__main__':unittest.main()
