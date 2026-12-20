import unittest
from types import SimpleNamespace
from csm_transposition_trial import command,trial
from rigid_body import RigidBody

class TranspositionTests(unittest.TestCase):
    def test_shortest_turn_sign_and_effort(self):
        def body(sign):
            return SimpleNamespace(body=RigidBody([[46500.,0.,0.],[0.,109000.,0.],[0.,0.,109000.]],[sign,0.,0.,0.],[0.]*3),
                position=[13.2,0.,0.],velocity=[0.]*3)
        b=body(1.)
        b.position=[0.]*3
        for sign in (-1.,1.):
            a=body(sign)
            f,m,u,angle,rate=command(a,b,[0.]*3,False,29000.)
            self.assertEqual(f,[0.]*3)
            self.assertAlmostEqual(abs(m[1]),1335.)
            self.assertAlmostEqual(u,890.)
            self.assertEqual(rate,0.)
            self.assertEqual(angle,2.)

    def test_invalid_boundaries(self):
        for kwargs in ({'dt':.05},{'fuel_kg':float('nan')},{'fuel_kg':-1}):
            with self.assertRaises(ValueError):
                trial({}, {}, {}, **kwargs)
        with self.assertRaises(ValueError):
            trial({'lm_attached':False},{},{})

