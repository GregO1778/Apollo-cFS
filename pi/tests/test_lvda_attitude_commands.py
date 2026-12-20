import math,unittest
from lvda_attitude_commands import decode,AttitudeCommands


class AttitudeCommandTests(unittest.TestCase):
    def test_clamp_ignores_accumulator_angle_and_clears_all_controlled_axes(self):
        c=AttitudeCommands()
        for n,port in enumerate((0o152,0o146,0o156),1):c.consume(self.frame(n,port,25))
        self.assertEqual(c.consume(self.frame(4,0o172,(1<<26)-1)),'clamp')
        self.assertTrue(c.snapshot()['clamped'])
        self.assertEqual(c.snapshot()['clamp_count'],1)
        self.assertTrue(all(x['radians']==0. for x in c.channels.values()))
        c.consume(self.frame(5,0o36,123));c.consume(self.frame(6,0o172,123))
        before=c.snapshot()
        with self.assertRaisesRegex(ValueError,'release behavior'):c.consume(self.frame(7))
        self.assertEqual(c.channels,before['channels']);self.assertEqual(c.sequence,6)

    def test_all_sign_magnitude_codes(self):
        for count in range(256):
            self.assertAlmostEqual(decode(count),count*math.pi/3000)
            self.assertAlmostEqual(decode(256+count),-count*math.pi/3000)
        self.assertEqual(decode(256),0.)

    def test_invalid_word_is_not_clamped_or_masked(self):
        for word in (-1,512,True,1.,float('nan')):
            with self.assertRaises(ValueError):decode(word)

    def frame(self,n,port=0o152,value=257,cycle=10):
        return dict(sequence=n,cycle=cycle,address=port,value=value)

    def test_all_stream_frames_count_but_only_ladder_ports_update(self):
        c=AttitudeCommands();self.assertFalse(c.snapshot()['channels']['roll']['received'])
        self.assertIsNone(c.consume(self.frame(1,0o36,123)))
        for n,port,axis in ((2,0o152,'roll'),(3,0o146,'pitch'),(4,0o156,'yaw')):
            self.assertEqual(c.consume(self.frame(n,port)),axis)
            self.assertAlmostEqual(c.channels[axis]['radians'],-math.pi/3000)
        self.assertEqual(c.sequence,4)

    def test_bad_frame_latches_fault_without_committing_command(self):
        for frame in (self.frame(3),self.frame(2,value=512),self.frame(2,cycle=9),self.frame(2,port=0o1000)):
            c=AttitudeCommands();c.consume(self.frame(1));before=c.snapshot()
            with self.assertRaises(ValueError):c.consume(frame)
            self.assertEqual(c.channels,before['channels']);self.assertEqual(c.sequence,1)
            with self.assertRaises(ValueError):c.consume(self.frame(2))

if __name__=='__main__':unittest.main()
