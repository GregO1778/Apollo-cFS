import unittest
from as512_mode_history import reconstruct

class InterruptedModes(unittest.TestCase):
    def sample(self, mode=3):
        frames = [dict(sequence=i, cycle=2*i, address=p, value=w) for i,(p,w)
                  in enumerate([(0o206,mode<<20),(0o206,0),(0o75,4),(0o404,9)],1)]
        return frames,[dict(frame=frames[-1],sender_mode=mode,receiver_mode=0,mode_matches=mode==0)]

    def test_nested(self):
        for mode in range(4):
            r=reconstruct(*self.sample(mode))
            self.assertEqual(r['pairs'],2)
            self.assertEqual(r['interrupted'][0]['announcement'],1)
            self.assertEqual(r['disagreements'],int(mode!=0))

    def test_damaged(self):
        frames,ev=self.sample()
        for fs,events in [(frames[:-1],[]),(frames,[]),(frames,ev*2),
                          (frames,[dict(ev[0],sender_mode=1)]),(frames[1:],ev),
                          (frames,[dict(ev[0],receiver_mode=1)]),([],[])]:
            with self.assertRaises(ValueError):reconstruct(fs,events)
