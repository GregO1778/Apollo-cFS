import unittest
from as512_position_history import PositionHistory, MARKER


class ScaleTests(unittest.TestCase):
    def setUp(self):
        self.history = PositionHistory()

    def emit(self, port, word):
        self.history.consume(dict(address=port,value=word))

    def test_phase_change_and_twos_complement(self):
        self.emit(0o206,0)
        self.emit(0o44,4)
        self.emit(0o206,2<<20)
        self.emit(0o20,MARKER)
        self.emit(0o206,0)
        self.emit(0o34,(1<<26)-1)
        self.assertEqual([r['metres'] for r in self.history.samples],[1.,-4.])
        self.emit(0o206,2<<20)
        with self.assertRaises(ValueError):
            self.emit(0o20,MARKER)

    def test_stale_mode_is_not_evidence(self):
        self.emit(0o206,0)
        self.emit(0o20,MARKER)
        self.emit(0o50,4)
        self.assertIsNone(self.history.marker)
        self.assertFalse(self.history.samples)
        self.assertEqual(len(self.history.missing_mode),1)

    def test_nonmatching_word(self):
        self.emit(0o206,2<<20)
        self.emit(0o20,MARKER^1)
        self.assertEqual(self.history.scale,23)
        with self.assertRaises(ValueError):
            self.emit(0o20,MARKER)
