import copy,json,math,tempfile,unittest
from pathlib import Path
from assess_lm_maintained_ascent import assess

class MaintainedAuditTests(unittest.TestCase):
    def fixture(self):
        r=[1737400.+18288.,0.,0.];v=[5.9436,math.sqrt(1679.299**2-5.9436**2),0.]
        row=dict(position=r,velocity=v,nav_position=r,nav_velocity=v,seconds=1.,fuel_kg=100.,engine_force_n=1.,dsky={})
        return dict(trace=[row,dict(row,seconds=2.,engine_force_n=0.)],vehicle=dict(ascent_engine=dict(maintained_on=False)),bridge_diagnostics=dict(commands_sent=2,commands_confirmed=2,recent_failures=[]))
    def run_case(self,mutate=None):
        a=self.fixture();b=copy.deepcopy(a)
        if mutate:mutate(b)
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'cfs').mkdir();(p/'native.json').write_text(json.dumps(a));(p/'cfs/powered-flight.json').write_text(json.dumps(b))
            return assess(p)['passed']
    def test_nominal(self):self.assertTrue(self.run_case())
    def test_missing_acknowledgment(self):self.assertFalse(self.run_case(lambda b:b['bridge_diagnostics'].update(commands_confirmed=1)))
    def test_trajectory_mutation(self):self.assertFalse(self.run_case(lambda b:b['trace'][0].update(position=[0.,0.,0.])))
    def test_truncated_vector(self):self.assertFalse(self.run_case(lambda b:b['trace'][0].update(nav_position=[1.])))
    def test_wrong_model(self):self.assertFalse(self.run_case(lambda b:b['vehicle'].update(ascent_engine={})))
if __name__=='__main__':unittest.main()
