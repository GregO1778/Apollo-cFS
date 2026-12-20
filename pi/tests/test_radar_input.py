import unittest
from original_runtime import Computer


class RadarInputTests(unittest.TestCase):
    def test_lm_accepts_six_raw_samples(self):
        computer = Computer('Luminary210')
        for selection in (1, 2, 4, 5, 6, 7):
            computer.command(dict(command='radar_sample', selection=selection,
                                  word=0o40123, good=True, high_scale=False))
        self.assertEqual(computer.status()['radar']['requests'], 0)

    def test_invalid_samples_are_rejected(self):
        computer = Computer('Luminary210')
        for fields in ({'selection': 3}, {'word': 32768}, {'word': True},
                       {'good': 1}, {'high_scale': 'false'}):
            command = dict(command='radar_sample', selection=1, word=0)
            command.update(fields)
            with self.assertRaises(ValueError):
                computer.command(command)

    def test_cm_does_not_accept_lm_radar(self):
        with self.assertRaises(ValueError):
            Computer('Artemis072').command(dict(command='radar_sample', selection=1, word=0))

    def test_engine_requests_sample_through_its_timed_radar_gate(self):
        computer=Computer('Luminary210');computer.advance(2)
        computer.command(dict(command='radar_sample',selection=7,word=12345))
        computer.command(dict(command='input',channel=0o13,value=0o17))
        computer.advance(.12)
        radar=computer.status()['radar']
        self.assertEqual((radar['requests'],radar['misses'],radar['word']),(1,0,12345))
