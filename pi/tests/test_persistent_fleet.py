from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from fleet_checkpoint import make
from persistent_fleet import load,persist,decode


class DurableTests(unittest.TestCase):
    def test_immutable(self):
        with TemporaryDirectory() as folder:
            p=Path(folder)/'save.json'
            identity={'runtime':'a'}
            b=make(identity,{},[],{})
            h=persist(p,b,identity)
            with self.assertRaises(FileExistsError):
                persist(p,make(identity,{},[],{'other':1}),identity)
            self.assertEqual(load(p,identity,h),b)
            self.assertEqual(list(Path(folder).iterdir()),[p])
            with self.assertRaises(ValueError):
                load(p,{'runtime':'b'},h)
            with self.assertRaises(ValueError):
                decode(p.read_bytes()[:-1],identity,h)
            with self.assertRaises(ValueError):
                decode(p.read_bytes(),identity,'0'*64)
