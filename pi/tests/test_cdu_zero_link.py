import unittest
from cdu_zero_link import CduZeroLink


class CduZeroTests(unittest.TestCase):
    def test_scheduled_zero_procedure_and_overlap_guard(self):
        from original_fleet import OriginalFleet
        fleet=OriginalFleet()
        try:
            fleet.command({'command':'load'})
            with self.assertRaises(ValueError):fleet.command({'command':'request_cdu_zero'})
            fleet.command({'command':'connect_navigation'})
            for axis in ('theta','phi','psi'):
                fleet.command({'command':'schedule','program':'FP8','at':0,
                    'input':{'command':'ags_signal','signal':axis,'value':42}})
            with self.assertRaises(ValueError):fleet.command({'command':'request_cdu_zero'})
            fleet.command({'command':'step','seconds':1})
            state=fleet.command({'command':'request_cdu_zero'})
            self.assertEqual(len(state['pending']),16)
            with self.assertRaises(ValueError):fleet.command({'command':'request_cdu_zero'})
            state=fleet.command({'command':'step','seconds':4})
            self.assertEqual(state['cdu_zero']['assertions_delivered'],1)
            self.assertEqual(state['computers']['FP8']['input_ports'][:3],[0,0,0])
            self.assertEqual(state['pending'],[])
        finally:fleet.close()

    def test_original_v40_n20_drives_the_link(self):
        from validate_cdu_zero import run
        result=run()
        self.assertTrue(result['passed'],result)

    def test_each_rising_edge_resets_each_axis_once(self):
        link=CduZeroLink();calls=[]
        state={'cdu_zero_assertions':1,'cdu_zero_cycle':42}
        link.deliver(state,.02,calls.append);link.deliver(state,.04,calls.append)
        self.assertEqual(calls,[0,1,2])
        link.deliver({'cdu_zero_assertions':3,'cdu_zero_cycle':100},.06,calls.append)
        self.assertEqual(calls,[0,1,2]*3)
        self.assertEqual(link.snapshot()['assertions_delivered'],3)

    def test_missing_regressed_or_overflowed_source_stops(self):
        link=CduZeroLink();link.deliver({'cdu_zero_assertions':1,'cdu_zero_cycle':42},.02,lambda axis:None)
        for state in ({},{'cdu_zero_assertions':0,'cdu_zero_cycle':42},
                      {'cdu_zero_assertions':2,'cdu_zero_cycle':41},
                      {'cdu_zero_assertions':66,'cdu_zero_cycle':43}):
            with self.assertRaises(ValueError):link.deliver(state,.04,lambda axis:None)


if __name__=='__main__':unittest.main()
