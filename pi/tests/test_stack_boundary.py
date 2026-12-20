from unittest import TestCase
from agc_decoder_checkpoint import save,restore
from agc_downlink_history import Definitions,Framer
from csm_stack_withdrawal import remainder,withdraw

class Boundary(TestCase):
    def test_restart(self):
        d=Definitions('Artemis072')
        f=Framer(d)
        f.consume(dict(sequence=1,cycle=22,address=0o34,value=0o77777))
        chain='11'*32
        obj,digest=save(f,chain)
        g=restore(d,obj,digest,chain)
        g.consume(dict(sequence=2,cycle=23,address=0o35,value=0o77340))
        self.assertEqual(len(obj['state']['words']),1)
        self.assertEqual(len(g.words),2)
        with self.assertRaises(ValueError):restore(d,obj,digest,'22'*32)
        with self.assertRaises(ValueError):restore(Definitions('Luminary210'),obj,digest,chain)
        obj['state']['cycle']+=1
        with self.assertRaises(ValueError):restore(d,obj,digest,chain)

    def test_geometry(self):
        a=[[2.,0,0],[0,2.,0],[0,0,2.]]
        b=[[1.,0,0],[0,1.,0],[0,0,1.]]
        self.assertEqual(remainder(2,a,1,b,[0,0,0])[1],b)
        with self.assertRaises(ValueError):remainder(2,a,1,b,[5,0,0])
        with self.assertRaises(ValueError):withdraw({},7.,-1)
