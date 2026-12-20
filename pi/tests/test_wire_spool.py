import tempfile,unittest
from pathlib import Path
from wire_spool import Spool,Inbox,acknowledge

class Transfer(unittest.TestCase):
 def setUp(self):
    r=tempfile.TemporaryDirectory()
    self.addCleanup(r.cleanup)
    self.root=Path(r.name)
    self.out=self.root/'sender'
    self.recv=self.root/'receiver'
    self.inbox=Inbox(self.recv)
 def test_disconnect_before_ack(self):
    sp=Spool(self.out,2,6)
    sp.write(b'abc\n')
    sp.write(b'def\n')
    sp.finish()
    a,b=sorted(self.out.glob('*.chunk'))
    with self.assertRaises(ValueError):self.inbox.store(b.name,b.read_bytes())
    with self.assertRaises(ValueError):self.inbox.store(a.name,b'ab')
    self.inbox.store(a.name,a.read_bytes())
    other=Inbox(self.recv)
    with self.assertRaises(ValueError):other.reader(2)
    for f in (a,b):
        receipt=other.store(f.name,f.read_bytes())
        self.assertTrue(acknowledge(self.out,receipt))
        self.assertFalse(acknowledge(self.out,receipt))
    source=other.reader(int((self.out/'count').read_text()))
    self.assertEqual(source.readline(),b'abc\n')
    self.assertEqual(source.readline(),b'def\n')
    self.assertFalse(source.read(1))
 def test_backpressure(self):
    waits=[]
    def drain():
        waits.append(1)
        f,=self.out.glob('*.chunk')
        acknowledge(self.out,self.inbox.store(f.name,f.read_bytes()))
    sp=Spool(self.out,1,2,drain)
    for _ in range(3):sp.write(b'x\n')
    sp.finish()
    self.assertEqual(len(waits),2)
    with self.assertRaises(ValueError):sp.write(b'x\n')
 def test_corruption(self):
    sp=Spool(self.out)
    sp.write(b'xy\n')
    sp.finish()
    f,=self.out.glob('*.chunk')
    self.inbox.store(f.name,f.read_bytes())
    (self.recv/f.name).write_bytes(b'bad\n')
    with self.assertRaises(ValueError):Inbox(self.recv)
    with self.assertRaises(ValueError):acknowledge(self.out,'../count')
    with self.assertRaises(ValueError):self.inbox.reader(1).readline()
