"""Real LVDC instructions and held-line validation, including rejected inputs."""
import json
from pathlib import Path
import tempfile
import unittest
from original_runtime import Computer
from lvda_interrupt_acceptance import write_harness, native
from original_cfs_client import encode

APP=Path(__file__).resolve().parents[1]


class InterruptLines(unittest.TestCase):
    def test_original_instruction_acknowledgement(self):
        with tempfile.TemporaryDirectory(dir=APP/'validation') as folder:
            profile=Path(folder)/'interrupt.tsv'
            metadata=write_harness(profile)
            result=native(profile)
            self.assertTrue(result['passed'])
            self.assertEqual(len(result['checks']),207)
            self.assertEqual(metadata['preserved_archived_words'],43500)

    def test_invalid_source_and_raw_interface_are_atomic(self):
        c=Computer('AS512')
        with self.assertRaises(ValueError):c.command(dict(command='interrupt_source',bit=18,level=1))
        c.command(dict(command='interrupt_enable'))
        c.command(dict(command='interrupt_source',bit=18,level=1))
        before=c.status()['interrupt_lines']
        for bit,level in ((0,1),(24,1),(25,1),(-1,1),(18,2),(True,1),(18,True)):
            with self.assertRaises(ValueError):c.command(dict(command='interrupt_source',bit=bit,level=level))
            self.assertEqual(c.status()['interrupt_lines'],before)
        self.assertEqual(c.lib.cpu_input(0o137,0),-1)
        self.assertEqual(c.lib.cpu_input_bit(0o137,18,0),-1)
        self.assertEqual(c.status()['interrupt_lines'],before)
        with self.assertRaises(ValueError):c.command(dict(command='interrupt_enable'))
        self.assertEqual(c.status()['interrupt_lines'],before)

    def test_reload_clears_line_mode_and_timer_bits_stay_internal(self):
        c=Computer('AS512');c.command(dict(command='interrupt_enable'))
        c.command(dict(command='interrupt_source',bit=18,level=1))
        self.assertEqual(c.lib.cpu_load(c.image_path),0)
        self.assertEqual(c.status()['interrupt_lines'],dict(enabled=False,sources=0,limited=0,latches=0))
        c.advance(.02)
        with self.assertRaises(ValueError):c.command(dict(command='interrupt_enable'))
        self.assertFalse(c.status()['interrupt_lines']['enabled'])

    def test_wire_protocol_has_distinct_operations(self):
        self.assertEqual(encode('LVDC','interrupt_source',18,1)[5],23)
        self.assertEqual(encode('LVDC','interrupt_enable',0,1)[5],24)


if __name__=='__main__':unittest.main()
