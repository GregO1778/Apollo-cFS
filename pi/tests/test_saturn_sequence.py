import copy
import tempfile
import unittest
from pathlib import Path
from saturn_sequence_acceptance import native, write_profile, verify, FOLDER
from original.lvdc_image import read_tsv


class SaturnSequenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = native()

    def test_original_timer_interrupts_reach_stage_commands(self):
        self.assertTrue(self.result['passed'])
        self.assertGreater(len(self.result['events']), 100)
        self.assertEqual(len(self.result['milestones']), 12)
        self.assertFalse(self.result['full_launch_validated'])

    def test_profile_preserves_every_archived_word_and_default_file(self):
        before = (FOLDER / 'AS512-runtime.tsv').read_bytes()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'test.tsv'
            report = write_profile(path)
            archive = read_tsv(FOLDER / 'LVDC-AS512.tsv')
            result = read_tsv(path)
            self.assertEqual(report['preserved_archived_words'], len(archive))
            self.assertTrue(all(result.get(k) == v for k, v in archive.items()))
        self.assertEqual((FOLDER / 'AS512-runtime.tsv').read_bytes(), before)

    def test_only_named_telemetry_buffers_are_initialized(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'test.tsv';report=write_profile(path)
            memory=read_tsv(path)
            self.assertEqual(report['added_zeroed_telemetry_words'],3072)
            for module in (0,1):
                for sector in range(1,8):
                    self.assertTrue(all(memory[module,sector,2,i]==0 for i in range(256)))
            self.assertNotIn((0,0,2,0o100),memory)

    def test_cannot_overwrite_source_image(self):
        for name in ('LVDC-AS512.tsv', 'AS512-runtime.tsv', 'yaASM.tsv'):
            with self.assertRaises(ValueError):
                write_profile(FOLDER / name)

    def test_missing_and_duplicate_events_are_rejected(self):
        events, state = self.result['events'], self.result['state']
        for bad in [events[1:], events + [events[-1]], list(reversed(events))]:
            with self.assertRaises(ValueError):
                verify(bad, state)

    def test_engine_fault_and_missing_stage_function_are_rejected(self):
        state = copy.deepcopy(self.result['state'])
        state['failure'] = 1
        with self.assertRaises(ValueError):
            verify(self.result['events'], state)
        events = copy.deepcopy(self.result['events'])
        for event in events:
            if event['stage_mask'] == 0o2000000 and event['address'] == 0o157:
                event['address'] = 0
        with self.assertRaises(ValueError):
            verify(events, self.result['state'])


if __name__ == '__main__':
    unittest.main()
