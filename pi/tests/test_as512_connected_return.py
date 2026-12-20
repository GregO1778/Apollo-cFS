import unittest
from as512_interrupted_transmissions import listing, table_sender

class ConnectedReturnTest(unittest.TestCase):
    def test_observed_return_and_corruptions(self):
        lines = listing()
        frame = dict(address=260, value=85042, cycle=125416088, sequence=2570285)
        tx = dict(start=125416087, hop=20255501, end=125416088,
                  instruction=154, output=True, acc=85042)
        link = dict(hop=32842336, end=125416087, next=20255501,
                    instruction=8144, acc=85042)
        result = table_sender(frame, 1, tx, link, lines)
        self.assertEqual(result['return_line'], 12932)
        self.assertFalse(result['mode_matches'])
        for key in link:
            with self.subTest(key=key), self.assertRaises(ValueError):
                table_sender(frame, 1, tx, {**link, key: 0}, lines)
