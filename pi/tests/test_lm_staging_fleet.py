import unittest
from original_fleet import OriginalFleet
from tests.test_lm_staging import configuration
from tests.test_stage_acquisition import STAGE

class StagingFleetTests(unittest.TestCase):
    def test_native_contact_route_and_bypass_rejection(self):
        f=OriginalFleet()
        try:
            f.command(dict(command='load'))
            f.command(dict(command='connect_vehicle',configuration=dict(attached_stage=STAGE,staging_sequence=configuration())))
            with self.assertRaises(ValueError):f.command(dict(command='schedule_stage',at=.02))
            with self.assertRaises(ValueError):f.command(dict(command='separate_stage'))
            f.command(dict(command='staging_contacts',master_arm=True,stage_fire=True,ces_fire=False,abort_stage=False))
            r=f.command(dict(command='step',seconds=.1))
            self.assertIsNone(r['fault']);self.assertEqual(r['vehicle']['stage_events'][0]['seconds'],.03)
            self.assertTrue(r['vehicle']['staging_sequence']['released'])
        finally:f.close()

if __name__=='__main__':unittest.main()
