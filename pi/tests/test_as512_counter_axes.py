import unittest
from as512_counter_axes import attribution,verify

class Axes(unittest.TestCase):
    def test_provenance(self):
        row=dict(field='D.VAZ1',line=577,kind='counter_pair',raw=16386,
                 counts=[1,2],absolute_velocity=False,platform_axis='Z',
                 input_port_octal='107',store_line=26847)
        self.assertTrue(verify([row]))
        self.assertFalse(verify([]))
        self.assertFalse(verify([dict(row,platform_axis='X')]))
        with self.assertRaises(ValueError):verify([dict(row,counts=[2,1])])
        with self.assertRaises(ValueError):attribution('D.VACX',290)
        self.assertIsNone(attribution('UNKNOWN',1))
