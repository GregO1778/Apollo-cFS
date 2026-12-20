import copy,unittest
from unittest.mock import patch
from package2_mission_configuration import configuration
from saturn_flight import SaturnFlight
class InterfaceCopyTests(unittest.TestCase):
    def test_optimized_transaction_matches_full_copy(self):
        a=SaturnFlight(configuration());a.iu_cooling.command(0o145,0.);a.propulsion.stages['SII']['tank_feed'].command(0o61,0.);b=copy.deepcopy(a)
        for _ in range(12):
            a.advance(a.seconds+.02)
            with patch.object(SaturnFlight,'_transaction_copy',lambda p:copy.deepcopy(p)):b.advance(b.seconds+.02)
        self.assertEqual(a.snapshot(),b.snapshot())
        candidate=a._transaction_copy()
        candidate.iu_cooling.water=0.;candidate.propulsion.stages['SII']['tank_feed'].gas=0.;candidate.sii_control_routing.contacts['A']=True
        self.assertGreater(a.iu_cooling.water,0);self.assertGreater(a.propulsion.stages['SII']['tank_feed'].gas,0);self.assertFalse(a.sii_control_routing.contacts['A'])
    def test_failure_does_not_commit_interface_state(self):
        p=SaturnFlight(configuration());before=p.snapshot()
        with patch('saturn_flight.SaturnPropulsion.advance',side_effect=ValueError('forced physical failure')):
            with self.assertRaises(ValueError):p.advance(.02)
        after=p.snapshot();after['fault']=None;self.assertEqual(before,after)
