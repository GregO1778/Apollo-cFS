"""LM10+ AOH volume 1, PDF page 175, ATCA DEAD BAND switch."""
import math
import unittest
from ags_atca import AgsAtca, estimate

class AtcaLimiter(unittest.TestCase):
    def test_limits_precede_rate_gyro_subtraction(self):
        for sign in (-1, 1):
            for switch in ('MIN', 'MAX', None):
                cfg = dict(estimate(), position_gain_s_inv=1.)
                if switch:
                    cfg['dead_band_switch'] = switch
                controller = AgsAtca(cfg)
                ports = [0]*17
                ports[8:11] = [0o377400 | (0o400000 if sign < 0 else 0)]*3
                controller.commands(0, ports, [.03]*3, [], True, 0o77777)
                for actual, degrees in zip(controller.demands, (5,10,5)):
                    expected = math.radians(degrees) if switch == 'MIN' else .26179938*511/512
                    if switch == 'MAX':
                        expected -= math.radians(5)
                    self.assertAlmostEqual(actual, sign*expected-.03)

    def test_manual_roll_bypasses_automatic_limit(self):
        controller = AgsAtca(dict(estimate(), dead_band_switch='MIN'))
        controller.commands(0, [0]*17, [0.]*3, [], True, 0o77777, 0o37757)
        self.assertEqual(controller.demands, [.1,0.,0.])

    def test_invalid_switch(self):
        with self.assertRaisesRegex(ValueError,'DEAD BAND'):
            AgsAtca(dict(estimate(), dead_band_switch='AUTO'))

    def test_minimum_pulse_cannot_drive_further_outward_at_limit(self):
        cfg = dict(estimate(), dead_band_switch='MIN', mode_control='auto',
                   position_gain_s_inv=.5, minimum_hold_s=.08,
                   pulse_acceleration_rad_s2=[.5]*3)
        for sign in (-1,1):
            ports = [0]*17
            ports[8] = 0o377400 | (0o400000 if sign < 0 else 0)
            for rate, expected in ((.06,0),(.03,math.radians(5)-.03),(.13,math.radians(5)-.13)):
                controller = AgsAtca(cfg)
                controller.commands(0,ports,[sign*rate,0.,0.],[],True,0o77777)
                self.assertAlmostEqual(controller.demands[0],sign*expected)

    def test_wide_band_retains_braking_and_excludes_manual_commands(self):
        for sign in (-1,1):
            for counts in (170,171):
                controller=AgsAtca(dict(estimate(),dead_band_switch='MAX',position_gain_s_inv=.5))
                ports=[0]*17
                ports[8:11]=[(counts<<8)|(0o400000 if sign<0 else 0)]*3
                controller.commands(0,ports,[sign*.04]*3,[],True,0o77777)
                excess=max(0.,counts*.26179938/512-math.radians(5))
                for demand in controller.demands:
                    self.assertAlmostEqual(demand,sign*(.5*excess-.04))
                controller.commands(.1,ports,[0.]*3,[],True,0o77777,0o37757)
                self.assertEqual(controller.demands,[.1,0.,0.])

    def test_wide_pulse_predictor_preserves_braking(self):
        for sign in (-1,1):
            for rate,blocked in ((.075,True),(.12,False)):
                c=AgsAtca(dict(estimate(),dead_band_switch='MAX',position_gain_s_inv=.5,
                               minimum_hold_s=.08,pulse_acceleration_rad_s2=[.5]*3))
                ports=[0]*17
                ports[8]=0o377400|(0o400000 if sign<0 else 0)
                c.commands(0,ports,[sign*rate,0.,0.],[],True,0o77777)
                if blocked:self.assertEqual(c.demands[0],0.)
                else:self.assertLess(sign*c.demands[0],0.)

    def test_wide_low_gain_retains_automatic_steering(self):
        c=AgsAtca(dict(estimate(),dead_band_switch='MAX',position_gain_s_inv=.125,
                       minimum_hold_s=.08,mode_control='auto',pulse_acceleration_rad_s2=[.5]*3))
        ports=[0]*17
        ports[8:11]=[0o377400]*3
        c.commands(0,ports,[0.]*3,[],True,0o77777)
        self.assertTrue(all(v>0 for v in c.demands))
