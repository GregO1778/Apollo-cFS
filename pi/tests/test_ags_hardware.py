"""Tests against the bundled yaAGS peripheral mappings, not a vehicle model."""
import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from original_runtime import OriginalSession
from original_fleet import OriginalFleet

class AgsHardware(unittest.TestCase):
    def setUp(self):self.session=OriginalSession();self.session.command({'command':'load','program':'FP8'})
    def tearDown(self):self.session.close()
    def signal(self,signal,value):return self.session.command({'command':'ags_signal','signal':signal,'value':value})
    def test_pgns_angle_integrators_accumulate_signed_counts_and_clear(self):
        self.assertEqual(self.signal('theta',10)['input_ports'][0],40)
        self.assertEqual(self.signal('theta',-3)['input_ports'][0],28)
        self.assertEqual(self.signal('theta',0)['input_ports'][0],0)
        s=self.signal('phi',-1)
        self.assertEqual(s['input_ports'][1],0o377774)
        self.assertEqual(s['input_ports'][0],0)
    def test_sensor_increments_are_consumed_by_the_original_inp_instructions(self):
        self.session.command({'command':'step','seconds':2})
        for name,port in [('q',9),('r',10),('p',11),('vx',12),('vy',13),('vz',14)]:
            self.assertEqual(self.signal(name,3)['input_ports'][port],3*64)
        s=self.session.command({'command':'step','seconds':.1})
        self.assertEqual(s['input_ports'][9:15],[0]*6)
    def test_downlink_pending_word_is_not_silently_overwritten(self):
        s=self.signal('downlink',0o123456)
        self.assertEqual(s['input_ports'][15],0o123456)
        self.assertFalse(s['downlink_ready'])
        with self.assertRaisesRegex(ValueError,'unread'):self.signal('downlink',7)
        self.assertEqual(self.session.command({'command':'state'})['input_ports'][15],0o123456)
    def test_synchronized_ags_signal_is_routed_only_to_ags(self):
        fleet=OriginalFleet()
        try:
            fleet.command({'command':'load'})
            fleet.command({'command':'schedule','at':.1,'program':'FP8','input':{'command':'ags_signal','signal':'vx','value':5}})
            s=fleet.command({'command':'step','seconds':.1})
            self.assertEqual(s['computers']['FP8']['input_ports'][12],320)
            self.assertEqual(s['computers']['Luminary210']['sensors']['pipa'],[0,0,0])
        finally:fleet.close()

if __name__=='__main__':unittest.main()
