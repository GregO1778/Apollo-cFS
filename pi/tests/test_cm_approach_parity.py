import copy,unittest
from cm_approach_parity import machine_state

class StateParityTests(unittest.TestCase):
    def sample(self):
        return dict(pc=12,a=65535,l=3,q=4,eb=5,fb=6,sensors=dict(cdu=[1,2,3],pipa=[4,5,6]),environment='bench',optics=[0,0],channel14=12,output_writes=42)
    def test_only_explicit_representation_differences_are_removed(self):
        a=self.sample();b=copy.deepcopy(a)
        b.pop('environment');b.pop('optics');b['sensors'].pop('pipa');b['cdu']=[1,2,3];b['a']=0xffffffff
        self.assertEqual(machine_state(a),machine_state(b))
        self.assertIn('pipa',a['sensors']);self.assertEqual(b['a'],0xffffffff)
    def test_control_counter_and_unknown_changes_remain_visible(self):
        for key in ('channel14','output_writes','pc','new_field'):
            a=self.sample();b=copy.deepcopy(a);b[key]=99
            self.assertNotEqual(machine_state(a),machine_state(b))
        a=self.sample();b=copy.deepcopy(a);b['sensors']['new_sensor']=99
        self.assertNotEqual(machine_state(a),machine_state(b))
    def test_disagreeing_sensor_alias_is_rejected(self):
        a=self.sample();a['cdu']=[2,2,3]
        with self.assertRaises(ValueError):machine_state(a)
    def test_invalid_register_is_rejected(self):
        a=self.sample();a['a']=0x10000
        with self.assertRaises(ValueError):machine_state(a)
