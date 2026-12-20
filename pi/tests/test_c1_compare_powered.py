import copy,json,unittest
from pathlib import Path
from c1_compare_powered import compare
APP=Path(__file__).resolve().parents[1]
class BackendParityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.native=json.loads((APP/'validation/c1-powered-ascent-native-cfs-clock.json').read_text())
        cls.cfs=json.loads((APP/'validation/c1-powered-ascent-cfs-20ms-v2/powered-flight.json').read_text())
    def test_recorded_full_flight_agrees(self):
        r=compare(self.native,self.cfs);self.assertTrue(r['passed']);self.assertEqual(r['samples'],750)
    def test_different_configuration_or_truncated_trace_rejected(self):
        for field in ('configuration','trace'):
            c=copy.deepcopy(self.cfs)
            if field=='configuration':c['vehicle']['configuration']['fuel_kg']+=1
            else:c['trace'].pop()
            with self.assertRaises(ValueError):compare(self.native,c)
    def test_execution_or_physical_mismatch_cannot_pass(self):
        for field in ('position','engine_force_n','commands_confirmed'):
            c=copy.deepcopy(self.cfs)
            if field=='position':c['trace'][20][field][0]+=1
            elif field=='engine_force_n':c['trace'][20][field]+=1
            else:c['bridge_diagnostics'][field]-=1
            self.assertFalse(compare(self.native,c)['passed'])
    def test_nonfinite_or_unverified_native_record_rejected(self):
        n=copy.deepcopy(self.native);n['trace'][20]['velocity'][0]=float('nan')
        with self.assertRaises(ValueError):compare(n,self.cfs)
        n=copy.deepcopy(self.native);n['source_unchanged_during_run']=False
        with self.assertRaises(ValueError):compare(n,self.cfs)
    def test_descent_attitude_and_rate_comparison(self):
        n=json.loads((APP/'validation/c1-powered-descent-native-cfs-clock.json').read_text())
        c=json.loads((APP/'validation/c1-powered-descent-cfs-20ms/powered-flight.json').read_text())
        self.assertTrue(compare(n,c)['passed'])
        c['trace'][5]['attitude']=[-v for v in c['trace'][5]['attitude']]
        self.assertTrue(compare(n,c)['passed'])
        c['trace'][5]['rate'][0]+=.001
        self.assertFalse(compare(n,c)['passed'])
        c['trace'][5]['attitude'][0]=float('nan')
        with self.assertRaises(ValueError):compare(n,c)
    def test_partial_rotation_history_rejected(self):
        c=copy.deepcopy(self.cfs);c['trace'][0]['attitude']=[1,0,0,0]
        with self.assertRaises(ValueError):compare(self.native,c)
if __name__=='__main__':unittest.main()
