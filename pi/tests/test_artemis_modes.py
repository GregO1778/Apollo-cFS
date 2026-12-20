import unittest
from agc_downlink_history import Definitions
from artemis_mode_history import mode, check_sources


class ArtemisModes(unittest.TestCase):
    def test_flags_and_low_bits(self):
        check_sources()
        d = Definitions('Artemis072')
        for bits, expected in [(0, 'inactive'), (0o20000, 'RCS'),
                               (0o40000, 'TVC'), (0o60000, 'Saturn')]:
            words = [0o77777, 0o77340] + [0]*198
            words[84] = bits | 4
            self.assertEqual(mode(d.decode(words)), expected)

    def test_wrong_program_and_offset(self):
        words = [0o77777, 0o77340] + [0]*198
        with self.assertRaises(ValueError):
            mode(Definitions('Luminary210').decode(words))
        pkt = Definitions('Artemis072').decode(words)
        next(f for f in pkt['fields'] if f['index'] == 84)['name'] = 'other'
        with self.assertRaises(ValueError):
            mode(pkt)


class RawRateTests(unittest.TestCase):
    def test_only_unresolved_pairs(self):
        from artemis_mode_history import raw_rate_counts
        pkt = dict(raw_words=[0,0,32767,32767,1,0,0,0], fields=[
            dict(index=i, custom='FormatAdotsOrOga', decode_error='missing' if i<6 else None)
            for i in range(0,8,2)])
        self.assertEqual(raw_rate_counts(pkt), dict(positive_zero=1, negative_zero=1, other=1))
        pkt['raw_words'] = [0]*5
        with self.assertRaises(ValueError):
            raw_rate_counts(pkt)
