import unittest
from original_fleet import OriginalFleet

class FleetNavigationTests(unittest.TestCase):
    def test_actual_downlink_delivery_and_restart(self):
        fleet=OriginalFleet()
        try:
            fleet.command({'command':'load'})
            state=fleet.command({'command':'connect_navigation'})
            self.assertEqual(state['quantum_seconds'],.001)
            state=fleet.command({'command':'step','seconds':1})
            self.assertGreater(state['navigation']['transmitted'],20)
            self.assertEqual(state['navigation']['accepted'],1)
            self.assertGreater(state['navigation']['blocked_while_unread'],10)
            self.assertFalse(state['fault'])
            fleet.command({'command':'request_navigation_receive'})
            state=fleet.command({'command':'step','seconds':6})
            self.assertGreater(state['navigation']['accepted'],10)
            self.assertEqual(state['pending'],[])
            with self.assertRaises(ValueError):fleet.command({'command':'connect_navigation'})
            self.assertIsNone(fleet.command({'command':'load'})['navigation'])
        finally:fleet.close()

if __name__=='__main__':unittest.main()
