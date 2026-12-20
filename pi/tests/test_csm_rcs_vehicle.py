import copy,math,unittest
from csm_rcs_vehicle import CsmRcsVehicle
from flight_radar import FlightRadar
from original_runtime import Computer


def configuration():
    jet=dict(name='test',channel=5,bit=1,direction_body=[1,0,0],location_body_m=[0,0,0],
             thrust_n=100.,isp_s=300.,time_constant_s=0.)
    return dict(dry_mass_kg=100.,dry_inertia_kg_m2=[[10,0,0],[0,10,0],[0,0,10]],
                fuel_inertia_per_kg_m2=[[.1,0,0],[0,.1,0],[0,0,.1]],position_m=[1000000.,0,0],velocity_m_s=[0,0,0],
                body_to_inertial=[1,0,0,0],body_rate_rad_s=[0,0,0],rcs=dict(fuel_kg=10.,enabled=True,jets=[jet],provenance='Synthetic jet fixture'),
                mu_m3_s2=1.,radius_m=1.,gravity=None,computer_control_enabled=True,provenance='Synthetic CM-interface fixture, not flight data')


def word(sequence,cycle,value,address=5):return dict(sequence=sequence,cycle=cycle,value=value,address=address)


class CsmVehicleTests(unittest.TestCase):
    def test_mission_scale_valve_tail_does_not_invent_unphysical_mass_loss(self):
        c=configuration();c['dry_mass_kg']=10000;c['dry_inertia_kg_m2']=[[20000,0,0],[0,60000,0],[0,0,60000]]
        c['rcs']['fuel_kg']=600;c['rcs']['jets'][0]['time_constant_s']=.01
        p=CsmRcsVehicle(c);p.consume(word(1,0,1),1000)
        for _ in range(150):p.step(.02)
        p.consume(word(2,3000,0),1000)
        for _ in range(150):p.step(.02)
        self.assertGreater(p.rcs.burned,0);self.assertIsNone(p.fault)
        self.assertEqual(p.body.rate,[0,0,0])
    def test_timed_firing_matches_rocket_equation_and_mass(self):
        p=CsmRcsVehicle(configuration());p.consume(word(1,0,1),1000)
        for _ in range(100):p.step(.01)
        burned=100/(300*9.80665)
        self.assertAlmostEqual(p.rcs.burned,burned,places=12)
        expected=300*9.80665*math.log(110/(110-burned))
        self.assertAlmostEqual(p.velocity[0],expected,delta=1e-10)
        self.assertEqual(p.body.rate,[0,0,0])

    def test_edge_timing_matches_manually_split_vehicle(self):
        a=CsmRcsVehicle(configuration());b=CsmRcsVehicle(configuration())
        a.propagate([word(1,5,1),word(2,15,0)],20,1000)
        b.step(.005);b.consume(word(1,5,1),1000);b.step(.010);b.consume(word(2,15,0),1000);b.step(.005)
        self.assertEqual(a.sequence,b.sequence);self.assertEqual(a.words,b.words)
        for x,y in zip(a.position+a.velocity,b.position+b.velocity):self.assertAlmostEqual(x,y,delta=1e-13)
        self.assertAlmostEqual(a.rcs.burned,b.rcs.burned,delta=1e-15)

    def test_internal_outputs_do_not_partition_physics_but_are_audited(self):
        a=CsmRcsVehicle(configuration());b=CsmRcsVehicle(configuration())
        a.propagate([word(1,0,1),word(2,5,17,7),word(3,10,0,0o34)],20,1000)
        b.propagate([word(1,0,1)],20,1000)
        self.assertEqual(a.sequence,3)
        self.assertEqual(a.position,b.position);self.assertEqual(a.velocity,b.velocity)
        self.assertEqual(a.rcs.snapshot(),b.rcs.snapshot())
        for rows in ([word(1,5,0,7),word(3,10,0,7)],
                     [word(1,10,0,7),word(2,5,0,7)],
                     [word(1,5,0o100000,7)], [word(1,21,0,7)]):
            p=CsmRcsVehicle(configuration());before=p.snapshot()
            with self.assertRaises(ValueError):p.propagate(rows,20,1000)
            self.assertEqual(p.seconds,0);self.assertEqual(p.sequence,0)
            self.assertEqual(p.rcs.snapshot(),before['rcs'])

    def test_offset_thrust_rotates_and_ownership_inhibits(self):
        c=configuration();c['rcs']['jets'][0]['location_body_m']=[0,1,0]
        p=CsmRcsVehicle(c);p.consume(word(1,0,1),1000);p.step(.02)
        self.assertLess(p.body.rate[2],0);self.assertLess(p.velocity[1],0)
        c['computer_control_enabled']=False;p=CsmRcsVehicle(c);p.consume(word(1,0,1),1000);p.step(.02)
        self.assertEqual(p.rcs.burned,0);self.assertEqual(p.body.rate,[0,0,0])

    def test_bad_stream_latches_fault_without_advancing_physics(self):
        p=CsmRcsVehicle(configuration());before=p.snapshot()
        with self.assertRaises(ValueError):p.propagate([word(2,5,1)],20,1000)
        self.assertTrue(p.fault);self.assertEqual(p.seconds,0);self.assertEqual(p.rcs.snapshot(),before['rcs'])
        with self.assertRaises(ValueError):p.step(.01)
        with self.assertRaises(ValueError):p.publish_radar(FlightRadar(dict(target_position_m=p.position,target_motion='external')))

    def test_surface_failure_is_atomic(self):
        c=configuration();c['position_m']=[1.01,0,0];c['velocity_m_s']=[-10,0,0]
        p=CsmRcsVehicle(c);before=p.snapshot()
        with self.assertRaises(ValueError):p.step(.02)
        self.assertEqual(p.position,before['position_m']);self.assertEqual(p.rcs.snapshot(),before['rcs'])

    def test_live_radar_uses_exact_state_without_second_extrapolation(self):
        p=CsmRcsVehicle(configuration());p.velocity=[100,0,0];p.step(.02)
        radar=FlightRadar(dict(target_position_m=[1e6,0,0],target_motion='external'))
        p.publish_radar(radar)
        samples=radar.readings([999000,0,0],[0,0,0],[1,0,0,0],1,p.seconds)
        self.assertTrue(next(s for s in samples if s['selection']==1)['good'])
        self.assertEqual(radar.snapshot()['target_state']['position_m'],p.position)
        from flight_radar import FT
        expected=math.floor((p.position[0]-999000)/(9.38*FT)+.5)
        self.assertEqual(next(s for s in samples if s['selection']==1)['word'],expected)
        self.assertEqual(radar.snapshot()['target_motion'],'external powered vehicle')
        with self.assertRaises(ValueError):radar.readings([999000,0,0],[0,0,0],[1,0,0,0],1,.04)
        with self.assertRaises(ValueError):p.publish_radar(radar)

    def test_original_artemis_startup_output_stream(self):
        c=Computer('Artemis072');c.command(dict(command='wire_enable'));p=CsmRcsVehicle(configuration())
        frames=[]
        for _ in range(10):
            c.advance(.02,ceil_boundary=True);batch=c.command(dict(command='wire_drain'))['frames'];frames+=batch
            p.propagate(batch,c.lib.cpu_cycles(),float(c.hz))
        self.assertGreater(len(frames),0);self.assertEqual(p.sequence,len(frames));self.assertIsNone(p.fault)
        self.assertFalse(p.snapshot()['complete_csm_modeled'])

if __name__=='__main__':unittest.main()
