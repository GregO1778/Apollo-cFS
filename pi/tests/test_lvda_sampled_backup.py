import itertools,unittest
from lvda_resolvers import sampled_backup_inputs,ideal_count,unpack


def words(x,y,z):
    def instruction(port):return (port<<5)|0o12
    return [(instruction(0o203 if z else 0o223)<<13)|instruction(0o203),
            (instruction(0o273 if y else 0o353)<<13)|instruction(0o303 if x else 0o363)]


class BackupResolverTests(unittest.TestCase):
    def test_all_eight_selections_map_returned_axis_not_next_request(self):
        angles=[-3,87,181]
        for modes in itertools.product((False,True),repeat=3):
            inputs,actual=sampled_backup_inputs(angles,words(*modes));self.assertEqual(actual,modes)
            self.assertEqual([v['port'] for v in inputs],[0o203 if modes[2] else 0o223,0o303 if modes[0] else 0o363,0o273 if modes[1] else 0o353])
            for value,angle,mode in zip(inputs,angles,modes):
                a,b,disagreement=unpack(value['value']);self.assertEqual(a,ideal_count(angle,backup=mode));self.assertEqual(a,b);self.assertFalse(disagreement)

    def test_observed_yaw_backup_preserves_roll_and_pitch_fine_scales(self):
        inputs,modes=sampled_backup_inputs([1,2,90],[0o203250152,0o353257152])
        self.assertEqual(modes,(False,False,True))
        self.assertEqual(unpack(inputs[2]['value'])[:2],(1008,1008))
        self.assertEqual(unpack(inputs[0]['value'])[0],358)

    def test_guidance_failure_discrete_cannot_pass_as_control_activity(self):
        from saturn_navigation_acceptance import check_control_activity
        state=dict(pc=0,cycles=236500,as512_navigation=dict(mode_code24=0))
        with self.assertRaisesRegex(ValueError,'guidance-failure'):
            check_control_activity(state,[dict(address=0o16,value=0o1200000,cycle=236425)],236400)
        self.assertEqual(check_control_activity(state,[dict(address=0o16,value=0o100000000,cycle=236425)],236400),236400)

    def test_unknown_order_and_modified_instructions_are_rejected(self):
        for pair in ([0,0],[-1,0],[(1<<26),0],[0o223250152,0o353257153]):
            with self.assertRaises(ValueError):sampled_backup_inputs([0,0,0],pair)

if __name__=='__main__':unittest.main()
