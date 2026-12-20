import json,unittest
from pathlib import Path
from as512_f1_inventory_calibration import calibrate,INVENTORY_LBM,POUND
from saturn_propulsion import SaturnPropulsion
from saturn_propulsion_acceptance import advance_to

class InventoryCalibrationTests(unittest.TestCase):
 def test_component_startup_matches_published_draw_without_trajectory_input(self):
  c=json.loads((Path(__file__).resolve().parents[1]/'scenarios/as512-estimate-v8/vehicle_config.json').read_text())
  c,r=calibrate(c);p=SaturnPropulsion(c['propulsion']);p.seconds=c['pad']['ignition_seconds'];p.ground_ignite()
  initial=[p.stages['SIC'][k] for k in ('fuel','oxidizer')]
  # Restart readiness is unrelated to this component-only first-stage check.
  p.start_preparation=None
  while p.seconds<c['pad']['release_seconds']:
   p.advance(min(p.seconds+.02,c['pad']['release_seconds']),101325.)
  final=[p.stages['SIC'][k] for k in ('fuel','oxidizer')]
  for i in range(2):
   expected=(INVENTORY_LBM['ignition'][i]-INVENTORY_LBM['release'][i])*POUND
   self.assertAlmostEqual(initial[i]-final[i],expected,places=6)
  self.assertFalse(r['trajectory_used_for_fitting']);self.assertFalse(r['independent_trajectory_validated'])
  self.assertGreater(p.stages['SIC']['fractions'][0],.99)
  self.assertAlmostEqual(p.mass+p.stages['SIC']['burned'],p.initial_mass,places=6)

if __name__=='__main__':unittest.main()
