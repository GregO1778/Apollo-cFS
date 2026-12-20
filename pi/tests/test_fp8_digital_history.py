import json
from pathlib import Path
import tempfile
import unittest
from fp8_digital_history import interpret, summarize, SOURCE


class DigitalTests(unittest.TestCase):
    def test_modes(self):
        for i in range(8):
            self.assertEqual(interpret('S0',i<<14)['selector'],i)
        for n in (1,16383,131072):
            self.assertEqual(interpret('S0',n)['kind'],'unresolved')

    def test_address(self):
        self.assertEqual(interpret('ADST',0o77)['octal'],'077')
        self.assertEqual(interpret('ADST',512)['kind'],'unresolved')

    def test_flags(self):
        for name in ('RMF','CMF'):
            self.assertTrue(interpret(name,0o400001)['asserted'])
            self.assertFalse(interpret(name,0o377777)['asserted'])

    def test_contacts(self):
        for bits in range(4):
            result=interpret('DISC1C',bits<<11)
            self.assertEqual(result['ascent_on'],not bits&1)
            self.assertEqual(result['descent_on'],not bits&2)

    def test_status(self):
        self.assertFalse(interpret('MU8S12',(3<<14)-1)['failure_branch'])
        self.assertTrue(interpret('MU8S12',3<<14)['failure_branch'])

    def test_no_guess(self):
        for n in ('DD','QL'):
            self.assertEqual(interpret(n,0)['kind'],'unresolved')
        for v in (-1,262144,False):
            with self.assertRaises(ValueError):interpret('CMF',v)

    def test_untrusted_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)/'data'
            p.write_bytes(b'')
            summary=Path(str(p)+'.summary.json')
            for source,error in [('other','source'),(SOURCE,'hash')]:
                summary.write_text(json.dumps(dict(definitions_sha256={'AGS':source},decoded_sha256='wrong')))
                with self.assertRaisesRegex(ValueError,error):summarize(p)
