import unittest
from unittest.mock import patch
from test_cm_lm_flight_link import Native, Bridge, plant
from cm_lm_flight_link import CmLmFlightLink
from c1_cfs_powered import CfsLmComputer
from p27_inputs import KEYS

class CrewNative(Native):
    def __init__(self,program):
        super().__init__(program);self.inputs=[];self.contacts=0o12345
    def cpu_input(self,address,value):
        self.inputs.append((self.cycles,address,value));return 0
    def cpu_input_bit(self,address,bit,level):
        self.inputs.append((self.cycles,address,bit,level))
        self.contacts=(self.contacts & ~(1<<bit)) | (level<<bit);return 0

class CrewLinkTests(unittest.TestCase):
    def pair(self):
        cm=CrewNative('Artemis072');lm=CrewNative('Luminary210')
        return cm,lm,CmLmFlightLink(cm,lm,plant())
    def test_key_advances_both_and_preserves_vehicle_feedback(self):
        cm,lm,link=self.pair();link.key('LM','VERB')
        self.assertEqual(lm.inputs,[(0,0o15,KEYS['VERB']),(200,0o15,0)])
        self.assertEqual(cm.inputs,[]);self.assertEqual((cm.cycles,lm.cycles),(300,300))
        self.assertEqual(link.boundaries,15);self.assertAlmostEqual(link.plant.lm.seconds,.3)
    def test_pro_preserves_other_contacts(self):
        cm,lm,link=self.pair();before=cm.contacts;link.key('CM','PRO')
        self.assertEqual(cm.contacts & ~(1<<13),before & ~(1<<13))
        self.assertTrue(cm.contacts & (1<<13));self.assertEqual(lm.inputs,[])
        self.assertEqual(cm.inputs,[(0,0o32,13,0),(200,0o32,13,1)])
    def test_invalid_input_changes_nothing(self):
        cm,lm,link=self.pair()
        for target,key in [('AGS','PRO'),('CM','BOGUS')]:
            with self.assertRaises(ValueError):link.key(target,key)
        self.assertEqual(cm.cycles,0);self.assertEqual(cm.inputs,[]);self.assertIsNone(link.fault)
    def test_failure_latches_without_replaying_or_releasing(self):
        cm,lm,link=self.pair();lm.fail=True
        with self.assertRaisesRegex(ValueError,'CPU failed'):link.key('CM','ENTER')
        before=list(cm.inputs)
        with self.assertRaises(ValueError):link.key('CM','ENTER')
        self.assertEqual(cm.inputs,before);self.assertEqual(len(cm.inputs),1);self.assertEqual(cm.advances,1)
    def test_cfs_keys_step_all_four_apps_once_per_boundary(self):
        bridge=Bridge()
        with patch('c1_cfs_powered.check_barrier'):
            cm=CfsLmComputer(bridge,'CM');lm=CfsLmComputer(bridge,'LM')
            cm.command(dict(command='wire_enable'));lm.command(dict(command='wire_enable'))
            link=CmLmFlightLink(cm,lm,plant());link.key('LM','PRO')
        steps=[x for x in bridge.calls if x[1]=='step']
        self.assertEqual(len(steps),60);self.assertEqual(cm.sequence,lm.sequence)
        contacts=[x for x in bridge.calls if x[1]=='input_bit']
        self.assertEqual(contacts,[('LM','input_bit',0o32|(13<<9),0),('LM','input_bit',0o32|(13<<9),1)])
