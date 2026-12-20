import json,tempfile,unittest
from pathlib import Path
from tests.test_wire_prefix_guard import record
from mission_wire_history import Ledger
from wire_spool import Spool
from finalize_wire_spool import finalize

class Finalize(unittest.TestCase):
 def setUp(self):
    d=tempfile.TemporaryDirectory()
    self.addCleanup(d.cleanup)
    self.path=Path(d.name)
    self.out=self.path/'out'
    self.source=self.path/'source'
    data=record('test').splitlines(keepends=True)
    sp=Spool(self.source,chunk_bytes=2048)
    for line in data:
        sp.write(line)
        row=json.loads(line)
        if row['kind']=='start':ledger=Ledger(row['state'])
        elif row['kind']=='barrier':ledger.barrier(row['state'])
    sp.finish()
    self.count=sp.seq
    self.history=dict(**ledger.status(),output_counts_reconciled=True)
 def test_verified(self):
    path,info=finalize(self.source,self.count,self.out,self.history)
    self.assertTrue(path.exists())
    self.assertEqual(info['barriers'],5)
 def test_bad_summary(self):
    self.history['barriers']+=1
    with self.assertRaises(ValueError):finalize(self.source,self.count,self.out,self.history)
    self.assertFalse(list(self.out.glob('*.segments.json')))
 def test_missing_chunk(self):
    with self.assertRaises(ValueError):finalize(self.source,self.count+1,self.out,self.history)
 def test_corruption(self):
    next(self.source.glob('*.chunk')).write_bytes(b'broken')
    with self.assertRaises(ValueError):finalize(self.source,self.count,self.out,self.history)
 def test_budget(self):
    with self.assertRaises(ValueError):finalize(self.source,self.count,self.out,self.history,segment=1024)
