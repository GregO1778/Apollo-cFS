import unittest
from original_fleet import OriginalFleet


class SharedCduTests(unittest.TestCase):
    def setUp(self):
        self.fleet=OriginalFleet()
        self.fleet.command({'command':'load'})

    def tearDown(self):
        self.fleet.close()

    def schedule(self,axis,count):
        return self.fleet.command({'command':'schedule','program':'Luminary210',
            'at':float(self.fleet.time),'input':{'command':'shared_cdu','axis':axis,'counts':count}})

    def test_mapping_signed_counts_wrap_and_zero_noop(self):
        self.fleet.command({'command':'connect_navigation'})
        self.fleet.command({'command':'step','seconds':2})
        for axis,count in zip('xyz',(7,-3,11)):self.schedule(axis,count)
        state=self.fleet.command({'command':'step','seconds':.1})
        self.assertEqual(state['computers']['Luminary210']['sensors']['cdu'],[7,32765,11])
        self.assertEqual(state['computers']['FP8']['input_ports'][:3],[131060,28,44])
        self.assertEqual(state['computers']['Artemis072']['sensors']['cdu'],[0,0,0])
        for axis in 'xyz':self.schedule(axis,0)
        state=self.fleet.command({'command':'step','seconds':.02})
        self.assertEqual(state['computers']['FP8']['input_ports'][:3],[131060,28,44])

    def test_requires_link_and_valid_counts(self):
        with self.assertRaises(ValueError):self.schedule('x',1)
        self.fleet.command({'command':'connect_navigation'})
        for axis,count in [('a',1),('x',True),('x',1001)]:
            with self.assertRaises(ValueError):self.schedule(axis,count)
        self.assertEqual(self.fleet.snapshot()['pending'],[])

    def test_common_zero_inhibits_before_either_delivery(self):
        self.fleet.command({'command':'connect_navigation'})
        self.schedule('x',5)
        self.fleet.states['Luminary210']['channel12']=0o20
        before=self.fleet.states['FP8']['input_ports'][:3]
        with self.assertRaisesRegex(ValueError,'inhibited'):self.fleet.apply_due()
        self.assertEqual(self.fleet.states['FP8']['input_ports'][:3],before)
        self.assertIsNotNone(self.fleet.fault)


if __name__=='__main__':unittest.main()
