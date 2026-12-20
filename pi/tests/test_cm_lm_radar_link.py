import copy,unittest
from unittest.mock import Mock,patch,PropertyMock
from test_cm_lm_flight_link import plant,Native
from cm_lm_flight_link import CmLmFlightLink
from flight_radar import FlightRadar
from lunar_environment import MU,RADIUS

def pair():
    p=plant();p.lm.radar=FlightRadar(dict(target_position_m=[1,0,2000000],target_motion='external'),MU,RADIUS)
    return p,Native('Artemis072'),Native('Luminary210')

class PairedRadarTests(unittest.TestCase):
    def test_live_cm_position_and_rotating_offset_velocity_each_boundary(self):
        p,cm,lm=pair();p.cm.position[0]=-100.;p.cm.body.rate=[0,0,.2]
        link=CmLmFlightLink(cm,lm,p,cm_radar_target=dict(location_body_m=[2,0,0],provenance='Synthetic antenna mount'))
        first=p.cm.position[:];v=p.cm.velocity[:];link.step()
        self.assertEqual(p.lm.radar.target,[first[0]+2,first[1],first[2]])
        self.assertEqual(p.lm.radar.target_velocity,[v[0],v[1]+.4,v[2]])
        self.assertEqual(p.lm.radar.external_seconds,0)
        link.step();self.assertEqual(p.lm.radar.external_seconds,.02)
        self.assertNotEqual(p.lm.radar.target,[first[0]+2,first[1],first[2]])

    def test_missing_or_conflicting_target_ownership_rejected_before_execution(self):
        p,cm,lm=pair()
        for config in (None,dict(location_body_m=[30,0,0],provenance='x'),dict(location_body_m=[0,0,0],provenance='')):
            with self.assertRaises(ValueError):CmLmFlightLink(cm,lm,p,cm_radar_target=config)
        self.assertEqual(cm.advances+lm.advances,0)
        with self.assertRaises(ValueError):CmLmFlightLink(cm,lm,plant(),cm_radar_target=dict(location_body_m=[0,0,0],provenance='x'))

    def test_antenna_binding_and_resolver_inputs_precede_cpu_step(self):
        p=plant();cm=Native('Artemis072');lm=Native('Luminary210');status=lm.status
        lm.status=lambda:{**status(),'channel33':0o77777}
        lm.cpu_input=Mock(return_value=0);lm.cpu_radar_resolver=Mock(return_value=0)
        p.lm.radar.bind_lgc=Mock();p.lm.radar.resolver_feedback=Mock(return_value=[2,-3])
        with patch.object(FlightRadar,'lgc_controlled',new_callable=PropertyMock,return_value=True):
            link=CmLmFlightLink(cm,lm,p);link.step()
        self.assertEqual(p.lm.radar.bind_lgc.call_count,1)
        self.assertEqual(lm.cpu_radar_resolver.call_args_list[0].args,(0o36,2))
        self.assertEqual(lm.cpu_radar_resolver.call_args_list[1].args,(0o35,-3))
        self.assertEqual(lm.cpu_input.call_args.args,(0o33,(0o77777|0o140)&~0o40&~2))

    def test_radar_failure_latches_before_either_cpu_runs(self):
        p,cm,lm=pair();lm.cpu_radar=Mock(return_value=-1)
        link=CmLmFlightLink(cm,lm,p,cm_radar_target=dict(location_body_m=[0,0,0],provenance='x'))
        with self.assertRaises(ValueError):link.step()
        with self.assertRaises(ValueError):link.step()
        self.assertEqual(cm.advances+lm.advances,0);self.assertEqual(link.phase,'radar_inputs')

if __name__=='__main__':unittest.main()

