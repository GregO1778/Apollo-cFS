import unittest
from as512_interrupted_transmissions import identify, listing, location, SITES, instruction


class InterruptedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lines = listing()

    def setUp(self):
        self.frame = dict(address=0o451, value=0, cycle=12)
        self.tx = dict(start=11, end=12, hop=27590946, acc=0, instruction=0o2472, output=True)
        self.link = dict(start=10, end=11, hop=(0o10 << 2) | (1 << 6) | (0o104 << 7),
                         acc=0, instruction=0o17720, next=self.tx['hop'])
        self.load = dict(start=9, end=10, hop=self.tx['hop'] - 128, next=self.tx['hop'],
                         acc=0, instruction=0o5377)
        self.samples = {10: self.load, 11: self.link, 12: self.tx}

    def resolve(self):
        return identify(self.frame, 0, 23, self.samples, self.lines)

    def test_observed_mode_preserved(self):
        result = self.resolve()
        self.assertEqual(result['receiver_mode'], 0)
        self.assertEqual(result['sender_mode'], 1)
        self.assertFalse(result['mode_matches'])
        self.assertEqual(result['sender_field'], 'D.VDCX')

    def test_wrong_return_not_accepted(self):
        self.link['next'] += 128
        with self.assertRaises(ValueError):
            self.resolve()

    def test_wrong_load_not_accepted(self):
        self.load['acc'] = 1
        with self.assertRaises(ValueError):
            self.resolve()

    def test_address_or_opcode_alone_is_insufficient(self):
        self.tx['instruction'] = 0o1612
        with self.assertRaises(ValueError):
            self.resolve()

    def test_pio_listing_addresses(self):
        for site, (n, _, _, port) in SITES.items():
            self.assertEqual(self.lines[n-1][5:15], site)
            ins = instruction(self.lines[n-1])
            self.assertEqual((ins >> 5 & 255) | ((ins >> 4 & 1) << 8), port)
            self.assertEqual(ins & 15, 0o12)
