import copy,unittest
from test_cm_lm_docking import coupled
from test_rcs_actuators import config as rcs_config
from lunar_environment import LunarEnvironment

def frame(seq,cycle,address,value):return dict(sequence=seq,cycle=cycle,address=address,value=value)
def state():return dict(channel30=0,channel11=0,channel5=0,channel6=0,channel12=0)

class CoupledWireTests(unittest.TestCase):
    def test_short_pulses_from_both_computers_are_not_lost(self):
        p=coupled();p.cm.config['computer_control_enabled']=True
        c=copy.deepcopy(p.lm.config);c['rcs']=rcs_config();p.lm=LunarEnvironment(c)
        before=state()
        result=p.propagate([frame(1,3,5,1),frame(2,12,5,0)],
                           [frame(1,4,5,1),frame(2,14,5,0)],before,0,20,1000)
        self.assertGreater(p.cm.rcs.burned,0);self.assertGreater(p.lm.rcs.burned,0)
        self.assertEqual(p.cm.words[5],0);self.assertEqual(result['output_state']['channel5'],0)
        self.assertEqual(before,state());self.assertEqual(p.lm_sequence,2)
        self.assertAlmostEqual(p.cm.seconds,.02);self.assertAlmostEqual(p.lm.seconds,.02)

    def test_no_edges_matches_shared_contact_step(self):
        a=coupled();b=copy.deepcopy(a)
        signals=a.step(.02,0o777777,state());result=b.propagate([],[],state(),0,20,1000)
        self.assertEqual(a.snapshot(),b.snapshot())
        self.assertEqual(signals['pipa'],result['pipa']);self.assertEqual(signals['asa'],result['asa'])

    def test_display_and_bank_records_do_not_partition_dynamics(self):
        a=coupled();b=copy.deepcopy(a)
        expected=a.propagate([],[],state(),0,20,1000)
        actual=b.propagate([frame(1,3,0o10,12),frame(2,12,0o163,7)],
                           [frame(1,4,0o10,14),frame(2,17,0o163,3)],state(),0,20,1000)
        self.assertEqual(a.cm.position,b.cm.position);self.assertEqual(a.lm.position,b.lm.position)
        self.assertEqual(a.cm.body.snapshot(),b.cm.body.snapshot())
        self.assertEqual(expected,actual);self.assertEqual(b.cm.sequence,2);self.assertEqual(b.lm_sequence,2)

    def test_ags_gyro_counts_preserved_across_output_edges(self):
        p=coupled();c=copy.deepcopy(p.lm.config);c['asa_gyro_calibration']={}
        p.lm=LunarEnvironment(c)
        result=p.propagate([],[frame(1,3,5,0),frame(2,8,5,0),frame(3,17,5,0)],state(),0,20,1000)
        self.assertEqual(result['asa_gyro'],[m.total for m in p.lm.asa_gyro])
        self.assertTrue(all(n>=639 for n in result['asa_gyro']))
        self.assertFalse(result['engine_on'])

    def test_missing_lm_frame_rolls_back_cm_pulse_and_contact(self):
        p=coupled();before=[x.snapshot() for x in (p.cm,p.lm,p.joint)]
        with self.assertRaisesRegex(ValueError,'Missing'):
            p.propagate([frame(1,3,5,1)],[frame(2,15,5,1)],state(),0,20,1000)
        self.assertEqual(before,[x.snapshot() for x in (p.cm,p.lm,p.joint)])
        self.assertEqual(p.lm_sequence,0)
        with self.assertRaises(ValueError):p.propagate([],[],state(),0,20,1000)

    def test_end_edge_applies_without_preceding_impulse(self):
        p=coupled();p.cm.config['computer_control_enabled']=True
        p.propagate([frame(1,20,5,1)],[],state(),0,20,1000)
        self.assertEqual(p.cm.rcs.burned,0)
        p.propagate([],[],state(),20,40,1000)
        self.assertGreater(p.cm.rcs.burned,0)

    def test_ceiling_clock_and_rejected_epoch(self):
        p=coupled();hz=1024000/12
        p.propagate([],[],state(),0,1707,hz)
        self.assertAlmostEqual(p.cm.seconds,1707/hz)
        self.assertAlmostEqual(p.lm.seconds,1707/hz)
        before=[x.snapshot() for x in (p.cm,p.lm,p.joint)]
        with self.assertRaises(ValueError):p.propagate([],[],state(),1706,3413,hz)
        self.assertEqual(before,[x.snapshot() for x in (p.cm,p.lm,p.joint)])

    def test_unmodeled_alignment_is_rejected(self):
        for address,value in ((0o174,3),(0o177,0),(0o255,4),(0o12,0o20)):
            p=coupled();before=[x.snapshot() for x in (p.cm,p.lm,p.joint)]
            with self.assertRaises(ValueError):p.propagate([],[frame(1,10,address,value)],state(),0,20,1000)
            self.assertEqual(before,[x.snapshot() for x in (p.cm,p.lm,p.joint)])
