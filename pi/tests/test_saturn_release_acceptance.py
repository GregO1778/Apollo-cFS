import unittest
from types import SimpleNamespace as S
from saturn_navigation_acceptance import check_releases
class ReleaseAcceptance(unittest.TestCase):
 def plant(self,names,pack=None,tower=False):
  return S(bodies=[S(name=n) for n in names],propulsion=S(jettison=pack),tower={'configuration':{'automatic_crew_after_aft_release_s':1.}} if tower else None)
 def test_configured_pack_does_not_invalidate_main_staging(self):
  check_releases(self.plant(['SIC','SII_AFT','TOWER','SII','SIVB_ULLAGE_PACK'],S(released=True),True))
  check_releases(self.plant(['SIC','SII_AFT','SII']))
 def test_missing_duplicate_unknown_and_wrong_order_still_fail(self):
  for names in (['SIC','SII'],['SIC','SII','SII_AFT'],['SIC','SII_AFT','SII','SII'],['SIC','SII_AFT','SII','UNKNOWN']):
   with self.assertRaises(ValueError):check_releases(self.plant(names))
 def test_physical_pack_and_required_tower_must_match(self):
  for p in (self.plant(['SIC','SII_AFT','SII'],S(released=True)),self.plant(['SIC','SII_AFT','SII','SIVB_ULLAGE_PACK'],S(released=False)),self.plant(['SIC','SII_AFT','SII'],tower=True)):
   with self.assertRaises(ValueError):check_releases(p)
if __name__=='__main__':unittest.main()
