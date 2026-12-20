import copy,unittest
from sm_disposal import SmDisposal,estimate
from test_csm_separation import SeparationTests

class DisposalTests(unittest.TestCase):
    def fixture(self,failed=False):
        p,s=SeparationTests().fixture();c=estimate()
        if failed:
            for x in c['circuits'].values():x['failed']=True
        s.disposal_config=c;s.command(p)
        for _ in range(3):p.step(.02)
        cm=s.finish(p)
        return p,cm,s
    def test_disconnected_controller_burns_retained_sm_inventory(self):
        p,cm,s=self.fixture();mass=s.released.mass;fuel=s.disposal.rcs.fuel;cm_before=cm.snapshot()
        for _ in range(1300):s.disposal.step(s.released,.02)
        self.assertGreater(s.disposal.burned,0)
        self.assertAlmostEqual(mass-s.released.mass,s.disposal.burned,places=7)
        self.assertAlmostEqual(fuel-s.disposal.rcs.fuel,s.disposal.burned,places=7)
        self.assertEqual(cm.snapshot(),cm_before)
        self.assertLess(s.disposal.impulse[0],0)
        self.assertFalse(any(s.disposal.rcs.electrical));self.assertFalse(any(s.disposal.rcs.valves))
    def test_surface_contact_consumes_only_precontact_impulse(self):
        p,cm,s=self.fixture();body=s.released
        body.position=[body.radius+1.,0.,0.];body.velocity=[-1000.,0.,0.]
        before_mass=body.mass;before_seconds=body.seconds
        s.disposal.step(body,.02)
        self.assertIsNotNone(body.impact);self.assertLess(body.seconds-before_seconds,.002)
        self.assertGreater(s.disposal.burned,0);self.assertLess(s.disposal.burned,.01)
        self.assertAlmostEqual(before_mass-body.mass,s.disposal.burned,places=8)
        snapshot=body.snapshot();fuel=s.disposal.rcs.fuel
        s.disposal.step(body,.02);self.assertEqual(body.snapshot(),snapshot);self.assertEqual(s.disposal.rcs.fuel,fuel)

    def test_failed_both_controllers_do_not_burn(self):
        p,cm,s=self.fixture(True);mass=s.released.mass
        for _ in range(10):s.disposal.step(s.released,.02)
        self.assertEqual(s.disposal.burned,0);self.assertEqual(s.released.mass,mass)
    def test_one_failed_controller_has_healthy_redundant_behavior(self):
        p,cm,s=self.fixture();q,d,t=self.fixture();s.disposal.config['circuits']['1']['failed']=True
        for _ in range(10):s.disposal.step(s.released,.02);t.disposal.step(t.released,.02)
        self.assertEqual(s.released.snapshot(),t.released.snapshot())
        self.assertEqual(s.disposal.burned,t.disposal.burned)

if __name__=='__main__':unittest.main()
