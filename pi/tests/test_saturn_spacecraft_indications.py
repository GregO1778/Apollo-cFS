import unittest,json
from saturn_spacecraft_indications import SpacecraftIndications,estimate
class IndicationsTests(unittest.TestCase):
    def update(self,r,**changes):
        q=dict(sii_fractions=[1.]*5,sivb_fraction=1.,sii_attached=True,sivb_attached=True,aft_released=False,ullage_force_n=0.);q.update(changes);r.advance(r.seconds+.02,**q)
    def test_redundant_engine_and_aft_feedback(self):
        r=SpacecraftIndications(estimate());self.update(r)
        r.command(0o174,r.seconds);r.command(0o54,r.seconds);self.update(r,sii_fractions=[1.,0.,1.,1.,1.],aft_released=True)
        self.assertEqual(r.outputs['sii_a'],[False,True,False,False,False]);self.assertEqual(r.outputs['sii_a'],r.outputs['sii_b']);self.assertTrue(r.outputs['aft_a']);self.assertTrue(r.outputs['aft_b'])
        self.update(r,sii_attached=False,aft_released=True,sii_fractions=[0.]*5);self.assertFalse(any(r.outputs['sii_a']));self.assertFalse(r.outputs['aft_b'])
    def test_sivb_enables_and_resets_are_independent(self):
        r=SpacecraftIndications(estimate());r.command(0o23,0);r.command(0o163,0);self.update(r,sivb_fraction=0)
        self.assertTrue(r.outputs['sivb_a']);self.assertTrue(r.outputs['sivb_b']);r.command(0o63,r.seconds);self.assertFalse(r.outputs['sivb_a']);self.assertTrue(r.outputs['sivb_b']);r.command(0o41,r.seconds);self.assertFalse(r.outputs['sivb_b'])
    def test_actual_ullage_is_distinct_from_command(self):
        r=SpacecraftIndications(estimate());r.command(0o176,0);self.update(r);self.assertTrue(r.outputs['ullage_commanded']);self.assertFalse(r.outputs['ullage_thrust_present'])
        self.update(r,ullage_force_n=10);self.assertTrue(r.outputs['ullage_thrust_present']);r.command(0o102,r.seconds);self.assertFalse(r.outputs['ullage_thrust_present'])
    def test_power_and_independent_open_wire(self):
        c=estimate();c['failed_open']=['sii_a'];r=SpacecraftIndications(c);r.command(0o174,0);r.command(0o54,0);self.update(r,sii_fractions=[0.]*5)
        self.assertFalse(any(r.outputs['sii_a']));self.assertTrue(all(r.outputs['sii_b']))
        r.config['powered']=False;self.update(r,sii_fractions=[0.]*5);self.assertFalse(any(r.outputs['sii_b']))
    def test_real_vehicle_feedback_and_serializable_state(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['spacecraft_indications']=estimate();p=SaturnFlight(c);t=168/2048000;p.advance(t)
        p.consume_selector(dict(sequence=1,cycle=1,stage_mask=0o40000000,address=0o163))
        self.assertTrue(p.spacecraft_indications.outputs['sivb_b'])
        p.propulsion.stages['SIVB']['commands']=[True];p.propulsion.stages['SIVB']['starts']=1
        for _ in range(20):p.advance(p.seconds+.02)
        self.assertFalse(p.spacecraft_indications.outputs['sivb_b']);json.dumps(p.snapshot())
    def test_invalid_feedback_does_not_change_state(self):
        r=SpacecraftIndications(estimate());before=r.snapshot()
        with self.assertRaises(ValueError):self.update(r,ullage_force_n=float('nan'))
        self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()
