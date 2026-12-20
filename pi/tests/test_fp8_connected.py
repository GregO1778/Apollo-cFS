import unittest
from fp8_connected_audit import read_epoch

class Epoch(unittest.TestCase):
    def test_multiple_wraps(self):
        for shift in [1<<31,1<<32,3<<32]:
            self.assertEqual(read_epoch((shift+1)&0xffffffff,shift-20,shift+30),shift+1)
    def test_previous_epoch(self):
        self.assertEqual(read_epoch(0xffffffff,(1<<32)-5,(1<<32)+5),(1<<32)-1)
    def test_reject(self):
        for case in ((3,4,8),(1,0,1<<32),(-2,0,10),(10,0,9),(1,2,1)):
            with self.assertRaises(ValueError):read_epoch(*case)
