import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from original_cfs_client import encode

class OriginalCfsWire(unittest.TestCase):
    def test_packet_is_fixed_network_order_and_signed(self):
        self.assertEqual(encode('AGS','ags_packet',0o14,-1).hex(),'41504f32020400000000000cffffffff')
        self.assertEqual(encode('LM','resume').hex(),'41504f32000100000000000000000000')
    def test_unknown_routes_cannot_be_encoded(self):
        with self.assertRaises(ValueError):encode('SHUTTLE','resume')
        with self.assertRaises(ValueError):encode('LM','reset-memory')

if __name__=='__main__':unittest.main()
