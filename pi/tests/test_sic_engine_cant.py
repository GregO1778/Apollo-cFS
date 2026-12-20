import copy,itertools,unittest
from sic_engine_cant import SicEngineCant,estimate
from saturn_flight_fixture import configuration
from saturn_flight import SaturnFlight
class CantTests(unittest.TestCase):
    def test_voting_failure_matrix_and_off_contacts(self):
        for faults in itertools.product((False,True),repeat=3):
            c=estimate(configuration()['engines']['SIC']);c['failed_open']=[n for n,v in zip('ABC',faults) if v];r=SicEngineCant(c)
            for a in (0o151,0o131,0o147):r.command(a,0)
            self.assertEqual(r.enabled,sum(faults)<=1)
            r.command(0o127,.1);r.command(0o34,.2);self.assertFalse(r.enabled)
    def test_no_power_no_bias_and_center_unchanged(self):
        c=estimate(configuration()['engines']['SIC']);c['powered']=False;r=SicEngineCant(c)
        for a in (0o151,0o131,0o147):r.command(a,0)
        self.assertEqual(r.bias(1),[0.,0.]);self.assertEqual(c['bias_rad'][0],[0.,0.])
    def test_cant_changes_physical_actuators_and_thrust(self):
        c=configuration();c['sic_cant']=estimate(c['engines']['SIC']);a=SaturnFlight(c);b=SaturnFlight(configuration())
        a.ground_ignite();b.ground_ignite()
        for address in (0o151,0o131):a.sic_cant.command(address,0)
        for i in range(25):a.advance((i+1)*.02);b.advance((i+1)*.02)
        self.assertNotEqual(a.force,b.force)
        self.assertLess(a.force[0],b.force[0]);self.assertTrue(a.snapshot()['sic_cant']['enabled'])
    def test_bad_parameter_rejection(self):
        c=estimate(configuration()['engines']['SIC']);c['bias_rad'][1][0]=float('nan')
        with self.assertRaises(ValueError):SicEngineCant(c)
if __name__=='__main__':unittest.main()
