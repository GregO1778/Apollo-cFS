import unittest
from original_fleet import OriginalFleet
from reference_frames import AttitudeCduLink


class FleetAttitudeTests(unittest.TestCase):
    def test_original_engines_track_recover_and_reject_competing_writes(self):
        f=OriginalFleet()
        try:
            f.command({'command':'load'})
            with self.assertRaises(ValueError):f.command({'command':'connect_attitude_cdu'})
            f.command({'command':'connect_vehicle','configuration':{
                'body_rate_rad_s':[AttitudeCduLink.quantum*5,0,0],'body_rate_start_s':2}})
            f.command({'command':'connect_navigation'})
            f.command({'command':'connect_attitude_cdu'})
            for name,command in [('Luminary210',{'command':'sensor','sensor':'cdu','axis':'x','counts':1}),
                                 ('FP8',{'command':'ags_signal','signal':'phi','value':1})]:
                with self.assertRaises(ValueError):f.command({'command':'schedule','at':0,'program':name,'input':command})
            s=f.command({'command':'step','seconds':4.02})
            self.assertEqual(s['computers']['Luminary210']['sensors']['cdu'],[10,0,0])
            self.assertEqual(s['computers']['FP8']['input_ports'][:3],[0,40,0])
            f.command({'command':'request_cdu_zero'})
            s=f.command({'command':'step','seconds':4.02})
            self.assertIsNone(s['fault'])
            self.assertEqual(s['attitude_cdu']['functional_recoveries'],1)
            self.assertFalse(s['attitude_cdu']['reacquiring'])
            self.assertEqual(s['computers']['Luminary210']['sensors']['cdu'],[30,0,0])
            self.assertEqual(s['computers']['FP8']['input_ports'][:3],[0,120,0])
            self.assertEqual(s['computers']['Artemis072']['sensors']['cdu'],[0,0,0])
        finally:f.close()


if __name__=='__main__':unittest.main()

