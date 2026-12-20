import math,unittest
from csm_separation import CsmSeparation
from csm_mass_properties import vehicle
from cm_entry_configuration import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from reference_frames import rotate


class SeparationTests(unittest.TestCase):
    def fixture(self):
        cm=configuration();full=vehicle()
        for key in ('mu_m3_s2','radius_m','gravity','position_m','velocity_m_s'):full[key]=cm[key]
        full['body_rate_rad_s']=[.01,.02,-.01]
        p=CsmRcsVehicle(full)
        s=CsmSeparation(cm,distance_m=3.,delay_s=.05,impulse_n_s=300.,provenance='Explicit estimated nominal fixture')
        return p,s

    def test_delay_redundancy_mass_momentum_imu_and_disconnection(self):
        p,s=self.fixture();before=p.snapshot();s.command(p,1);s.command(p,2)
        self.assertEqual(s.commanded['circuit'],1)
        with self.assertRaises(ValueError):s.finish(p)
        self.assertEqual(before,p.snapshot())
        for _ in range(3):p.step(.02)
        imu_before=[a+b for a,b in zip(p.position,rotate(p.body.attitude,p.navigation.arm))]
        cm=s.finish(p);record=s.record['mechanics']
        self.assertIsNone(cm.sps);self.assertEqual(len(cm.rcs.jets),12)
        self.assertEqual(cm.seconds,p.seconds);self.assertEqual(cm.sequence,p.sequence)
        self.assertEqual(cm.words,{5:0,6:0})
        self.assertAlmostEqual(cm.dry+cm.rcs.fuel+s.released.mass,before['mass_kg'])
        for k in ('linear_momentum','angular_momentum_about_original_com'):
            for a,b in zip(record[k+'_before'],record[k+'_after']):self.assertAlmostEqual(a,b,delta=max(1e-6,abs(a)*1e-12))
        imu_after=[a+b for a,b in zip(cm.position,rotate(cm.body.attitude,cm.navigation.arm))]
        for a,b in zip(imu_before,imu_after):self.assertAlmostEqual(a,b,places=8)
        dv=rotate(cm.body.attitude,[300/(cm.dry+cm.rcs.fuel),0,0])
        for i in range(3):
            actual=(cm.navigation.pipa[i]-p.navigation.pipa[i]+float(cm.navigation.remainders[i]-p.navigation.remainders[i]))*.0585
            self.assertAlmostEqual(actual,dv[i],places=12)
        with self.assertRaises(ValueError):s.finish(p)
        mass=s.released.mass;s.released.step(.02)
        self.assertEqual(s.released.mass,mass)

    def test_rejects_active_propulsion_without_latching_command(self):
        for key,word in ((5,1),(6,1),(0o11,0o10000)):
            p,s=self.fixture();p.words[key]=word
            with self.assertRaises(ValueError):s.command(p)
            self.assertIsNone(s.commanded)

    def test_invalid_decomposition_is_atomic(self):
        p,s=self.fixture();s.command(p);p.step(.02);p.step(.02);p.step(.02)
        s.distance=100.;before=p.snapshot()
        with self.assertRaises(ValueError):s.finish(p)
        self.assertEqual(before,p.snapshot());self.assertIsNone(s.released)

    def test_restarted_rcs_during_pyro_delay_rejects_release(self):
        p,s=self.fixture();s.command(p)
        for _ in range(3):p.step(.02)
        p.words[5]=1
        with self.assertRaisesRegex(ValueError,'quiescent'):s.finish(p)
        self.assertIsNone(s.released)

    def test_heating_history_survives_cm_sm_handover(self):
        from cm_entry_environment import CmEntryEnvironment,estimated_configuration
        p,s=self.fixture();p.entry_environment=CmEntryEnvironment(estimated_configuration())
        p.entry_environment.heat_load=123.5;p.config['entry_environment']=estimated_configuration()
        s.cm['entry_environment']=estimated_configuration();s.command(p)
        for _ in range(3):p.step(.02)
        expected=p.entry_environment.heat_load;cm=s.finish(p)
        self.assertEqual(cm.entry_environment.heat_load,expected)
        self.assertIsNot(cm.entry_environment,p.entry_environment)


    def test_wire_handover_splits_at_release_and_advances_both_bodies(self):
        p,s=self.fixture();s.command(p);p.step(.02);p.step(.02)
        cm=s.propagate(p,[],60,1000.)
        self.assertAlmostEqual(s.record['seconds'],.05)
        self.assertAlmostEqual(cm.seconds,.06);self.assertAlmostEqual(s.released.seconds,.06)
        self.assertEqual(p.seconds,.04);self.assertIsNotNone(p.sps)
        self.assertIsNone(cm.sps)
        cm=s.propagate(cm,[],80,1000.)
        self.assertAlmostEqual(s.released.seconds,.08);self.assertAlmostEqual(cm.seconds,.08)

    def test_failed_post_release_interval_rolls_back_all_bodies(self):
        p,s=self.fixture();s.command(p);p.step(.02);p.step(.02);before=p.snapshot()
        # Invalid sequence after the cut must not commit a released body.
        rows=[dict(sequence=2,cycle=55,address=5,value=0)]
        with self.assertRaises(ValueError):s.propagate(p,rows,60,1000.)
        self.assertEqual(p.snapshot(),before);self.assertIsNone(s.record);self.assertIsNone(s.released)
        with self.assertRaises(ValueError):s.propagate(p,[],60,1000.)

    def test_wire_handover_matches_explicit_cycle_split(self):
        p,s=self.fixture();q,t=self.fixture();s.command(p);t.command(q)
        for v in (p,q):v.step(.02);v.step(.02)
        rows=[dict(sequence=1,cycle=55,address=5,value=1)]
        actual=s.propagate(p,rows,60,1000.)
        q.propagate([],50,1000.);q=t.finish(q);q.propagate(rows,60,1000.);t.released.step(.06-.05)
        self.assertEqual(actual.snapshot(),q.snapshot());self.assertEqual(s.record,t.record)
        self.assertEqual(s.released.snapshot(),t.released.snapshot())

if __name__=='__main__':unittest.main()
