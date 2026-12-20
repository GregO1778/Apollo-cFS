import unittest
from csm_mass_properties import vehicle,return_vehicle
from lm_cm_retained_handoff import dap_mass_word
class InitialInventoryTests(unittest.TestCase):
 def test_original_crew_mass_tracks_the_actual_preflight_inventory(self):
  self.assertEqual(dap_mass_word(vehicle()),'27924')
  c=return_vehicle();self.assertEqual(dap_mass_word(c),str(round((c['dry_mass_kg']+c['rcs']['fuel_kg']+c['sps']['fuel_kg']+c['sps']['oxidizer_kg'])/.45359237)))
 def test_invalid_load_is_rejected_before_original_execution(self):
  from run_lm_retained_handoff_cfs_acceptance import flight
  from unittest.mock import patch
  c=return_vehicle();c['sps']['fuel_kg']=-1
  with patch('isolated_agc.IsolatedAgc') as create:
   with self.assertRaises(ValueError):flight(cm_configuration=c)
   create.assert_not_called()
if __name__=='__main__':unittest.main()
