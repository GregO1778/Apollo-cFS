import sys,unittest
from native_memory_checkpoint import branch


class MemoryCheckpointTests(unittest.TestCase):
    @unittest.skipUnless(sys.platform=='linux','Linux native worker')
    def test_state_isolation(self):
        a=[]
        def step():
            a.append(1)
            return a
        self.assertEqual(branch(step),[1])
        self.assertEqual(branch(step),[1])
        self.assertEqual(a,[])
        with self.assertRaises(RuntimeError):
            branch(lambda:1/0)
        self.assertEqual(branch(step),[1])

    @unittest.skipUnless(sys.platform=='linux','Linux native worker')
    def test_bounds(self):
        for timeout in (-1,0,False,601):
            with self.assertRaises(ValueError):
                branch(lambda:0,timeout)

    @unittest.skipIf(sys.platform=='linux','Linux native worker')
    def test_unsupported(self):
        with self.assertRaises(RuntimeError):
            branch(lambda:0)
