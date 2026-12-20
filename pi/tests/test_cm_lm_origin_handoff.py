import copy,math,unittest
from cm_lm_origin_handoff import transfer
from cm_lm_docking import CmLmDocking
from cm_lm_flight_link import CmLmFlightLink
from spacecraft_docking import DockingJoint,configuration
from test_csm_origin_handoff import fixture as origin_fixture
from test_lm_docking_loads import lm as lunar_vehicle
from test_cm_lm_flight_link import Native

def case():
    cm,destination,args=origin_fixture();lm=lunar_vehicle();lm.gravity=copy.deepcopy(cm.gravity)
    lm.position=[cm.position[0]-250.,0.,0.];lm.velocity=[-1.,1500.,0.]
    joint=DockingJoint(configuration());joint.phase='released'
    plant=CmLmDocking(cm,lm,joint,'Shared axes before independent-origin handoff')
    computer=Native('Artemis072');lgc=Native('Luminary210')
    link=CmLmFlightLink(computer,lgc,plant)
    return link,destination,args

class IndependentOriginTests(unittest.TestCase):
 def test_retains_objects_computers_and_coast_through_translation(self):
    link,g,args=case();p=link.plant;ids=[id(x) for x in (p.cm,p.lm,p.joint,link.cm,link.lm)];baseline=copy.deepcopy(p)
    record=transfer(link,g,**args)
    self.assertEqual(ids,[id(x) for x in (p.cm,p.lm,p.joint,link.cm,link.lm)])
    self.assertFalse(record['computer_state_modified']);self.assertEqual((link.cm.cycles,link.lm.cycles),(0,0))
    baseline.step(.02,0o777777);link.step()
    self.assertEqual(link.cm.cycles,link.lm.cycles);self.assertEqual(p.cm.seconds,p.lm.seconds)
    self.assertEqual(p.lm.position,baseline.lm.position);self.assertEqual(p.lm.velocity,baseline.lm.velocity)
    origin=[args['origin_position_m'][i]+.5*args['origin_acceleration_m_s2'][i]*.02**2 for i in range(3)]
    self.assertLess(math.dist(baseline.cm.position,[p.cm.position[i]+origin[i] for i in range(3)]),1e-6)
    self.assertEqual(p.cm.navigation.pipa,baseline.cm.navigation.pipa)
    self.assertIsNone(p.cm.external_wrench);self.assertEqual(p.lm.external_wrench['force_inertial_n'],[0.,0.,0.])
    self.assertEqual(p.joint.phase,'released')
 def test_invalid_load_clock_contact_or_field_is_atomic(self):
    for fault in ('load','clock','contact','range','gravity','radar'):
     with self.subTest(fault=fault):
      link,g,args=case();p=link.plant
      if fault=='load':p.cm.set_external_wrench([1.,0.,0.],[0.,0.,0.])
      elif fault=='clock':link.cm.cycles=20
      elif fault=='contact':p.joint.phase='hard_docked'
      elif fault=='range':p.cm.position=p.lm.position[:]
      elif fault=='gravity':args['origin_acceleration_m_s2']=[1.,0.,0.]
      else:link.cm_radar_target={'location_body_m':[0.,0.,0.]}
      before=p.snapshot()
      with self.assertRaises(ValueError):transfer(link,g,**args)
      self.assertEqual(before,p.snapshot());self.assertFalse(hasattr(p,'origin_transfer'))
 def test_reconnection_or_second_translation_rejected(self):
    link,g,args=case();transfer(link,g,**args)
    with self.assertRaises(ValueError):transfer(link,g,**args)
    p=link.plant;before=p.snapshot();p.cm.set_external_wrench([1.,0.,0.],[0.,0.,0.]);before=p.snapshot()
    with self.assertRaises(ValueError):p.step(.02,0o777777)
    self.assertEqual(p.cm.snapshot(),before['cm'])
if __name__=='__main__':unittest.main()
