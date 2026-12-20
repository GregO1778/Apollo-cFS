import unittest,math
from unittest.mock import patch
from test_cm_lm_flight_link import Native,plant
from test_cm_lm_ags_control import Ags
from cm_lm_flight_link import CmLmFlightLink

class Transmitter(Native):
    def __init__(self):super().__init__('Luminary210');self.rows=[];self.enabled=False
    def command(self,c):
        if c['command']=='navigation_enable':self.enabled=True
        if c['command']=='navigation_drain':
            rows=self.rows;self.rows=[];return dict(frames=rows)
        return dict(frames=[])

class NavigationTests(unittest.TestCase):
    def test_delivery_delay_and_unread_word_drop(self):
        cm=Native('Artemis072');lm=Transmitter();ags=Ags()
        link=CmLmFlightLink(cm,lm,plant(),ags=ags,navigation=True)
        # Original AGC source-cycle frequency: 1 cycle + 20 ms is after .02.
        lm.rows=[dict(word=123,cycle=1)];link.step()
        self.assertTrue(lm.enabled);self.assertEqual(link.navigation.accepted,0)
        link.step();self.assertIn((0o17,123),ags.packets)
        self.assertEqual(link.navigation.accepted,1)
        original=ags.cpu_port_packet
        ags.cpu_port_packet=lambda c,w:-2 if c==0o17 else original(c,w)
        lm.rows=[dict(word=456,cycle=2)];link.step()
        self.assertEqual(link.navigation.blocked,1);self.assertEqual(len(link.navigation.pending),0)

    def test_physical_cdu_increments_reach_both_original_interfaces(self):
        cm=Native('Artemis072');lm=Transmitter();ags=Ags()
        link=CmLmFlightLink(cm,lm,plant(),ags=ags,navigation=True)
        quantum=2*math.pi/32768
        with patch('cm_lm_flight_link.gimbal_angles',return_value=[12.1*quantum,-8.1*quantum,4.1*quantum]):link.step()
        self.assertEqual([p for p in ags.packets if p[0]<3],[(1,12),(0,(-8)&0o777777),(2,4)])
        self.assertEqual(len(lm.pulses),24)
        self.assertEqual(link.counts,[12,-8,4])
        # The deliberately non-updating fake receiver must fail before another CPU step.
        with self.assertRaisesRegex(ValueError,'angle counters'):link.step()
        self.assertEqual(cm.advances,1)

    def test_zero_motion_never_resets_an_angle_integrator(self):
        cm=Native('Artemis072');lm=Transmitter();ags=Ags()
        link=CmLmFlightLink(cm,lm,plant(),ags=ags,navigation=True);link.step()
        self.assertFalse(any(p[0]<3 for p in ags.packets))

    def test_mismatched_initial_angle_rejected_before_link_enable(self):
        lm=Transmitter();ags=Ags();ags.inputs[1]=4
        with self.assertRaisesRegex(ValueError,'angle counters'):
            CmLmFlightLink(Native('Artemis072'),lm,plant(),ags=ags,navigation=True)
        self.assertFalse(lm.enabled)

    def test_rejected_angle_delivery_latches_execution(self):
        cm=Native('Artemis072');lm=Transmitter();ags=Ags()
        link=CmLmFlightLink(cm,lm,plant(),ags=ags,navigation=True)
        ags.cpu_port_packet=lambda *args:-1
        with patch('cm_lm_flight_link.gimbal_angles',return_value=[.001,0,0]):
            with self.assertRaisesRegex(ValueError,'angle pulse'):link.step()
        with self.assertRaisesRegex(ValueError,'angle pulse'):link.step()
        self.assertEqual(cm.advances,1)

    def test_receiver_error_latches_whole_session(self):
        cm=Native('Artemis072');lm=Transmitter();ags=Ags()
        link=CmLmFlightLink(cm,lm,plant(),ags=ags,navigation=True)
        original=ags.cpu_port_packet
        ags.cpu_port_packet=lambda c,w:-1 if c==0o17 else original(c,w)
        lm.rows=[dict(word=123,cycle=0)]
        with self.assertRaisesRegex(ValueError,'uncertain'):link.step()
        with self.assertRaises(ValueError):link.step()
        self.assertEqual(cm.advances,1)

    def test_receiver_and_future_transmission_are_checked(self):
        cm=Native('Artemis072');lm=Transmitter()
        with self.assertRaisesRegex(ValueError,'owned AGS'):CmLmFlightLink(cm,lm,plant(),navigation=True)
        link=CmLmFlightLink(cm,lm,plant(),ags=Ags(),navigation=True)
        lm.rows=[dict(word=123,cycle=100)]
        with self.assertRaisesRegex(ValueError,'Future'):link.step()

if __name__=='__main__':unittest.main()
