import unittest,math
from cm_entry_configuration import jets, configuration
from csm_rcs_vehicle import CsmRcsVehicle
from rcs_actuators import RcsActuators


class EntryJetTests(unittest.TestCase):
    def test_original_masks_produce_signed_independent_couples(self):
        for channel, mask, axis, sign in ((5,0o5,1,1),(5,0o12,1,-1),
                                         (5,0o120,2,1),(5,0o240,2,-1),
                                         (6,0o5,0,1),(6,0o12,0,-1)):
            c = configuration()['rcs'];c['jets'] = jets(response_s=1e-9)
            r = RcsActuators(c).step(.02, mask if channel==5 else 0, mask if channel==6 else 0, True)
            self.assertLess(max(abs(x) for x in r['force_body_n']), 1e-8)
            for i,t in enumerate(r['torque_body_nm']):
                if i==axis:self.assertAlmostEqual(t,sign*2*(1.5 if axis==0 else .75)*413.7,delta=.001)
                else:self.assertAlmostEqual(t,0.)

    def test_unused_sm_wires_cannot_fire_cm_jets(self):
        p = CsmRcsVehicle(configuration())
        p.words[6]=0o360;p.step(.02)
        self.assertEqual(p.rcs.burned,0.)
        self.assertEqual(len(p.rcs.jets),12)

    def test_nominal_roll_acceleration_matches_source_dap_design(self):
        p=CsmRcsVehicle(configuration())
        self.assertAlmostEqual(2*1.5*413.7/p.body.inertia[0][0],math.radians(9.1),places=14)

    def test_invalid_mount_or_performance_rejected(self):
        for kwargs in (dict(radius_m=-1),dict(thrust_n=float('nan')),dict(isp_s=0)):
            with self.assertRaises(ValueError):jets(**kwargs)


if __name__=='__main__':unittest.main()
