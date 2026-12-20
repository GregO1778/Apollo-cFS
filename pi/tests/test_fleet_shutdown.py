import atexit,unittest
from unittest.mock import Mock
from original_fleet import OriginalFleet
class FleetShutdownTests(unittest.TestCase):
 def test_one_surviving_worker_does_not_prevent_other_shutdowns(self):
  fleet=OriginalFleet();atexit.unregister(fleet.close)
  failed=Mock();failed.close.side_effect=[ValueError('worker alive'),None];healthy=Mock()
  fleet.sessions={'LM':failed,'AGS':healthy};fleet.states={'LM':{},'AGS':{}}
  try:
   with self.assertRaisesRegex(ValueError,'shutdown is incomplete'):fleet.close()
   healthy.close.assert_called_once();self.assertEqual(set(fleet.sessions),{'LM'});self.assertEqual(set(fleet.states),{'LM'});self.assertFalse(fleet.closed)
   fleet.close();self.assertTrue(fleet.closed);self.assertEqual(fleet.sessions,{});self.assertEqual(failed.close.call_count,2);healthy.close.assert_called_once()
  finally:
   failed.close.side_effect=None;fleet.close()
