"""Synthetic timing contracts, not Apollo flight calibration."""
import copy
import unittest
from transponder_link import TransponderLink
from antenna_acquisition import AntennaAcquisition
from test_category_d_radar import transponder, coupled

def timed():
    c=transponder()
    c["timing"]={"acquisition_seconds":.1,"loss_seconds":.05}
    return c

class TransponderTimingTests(unittest.TestCase):
    def test_requires_continuous_acquisition_and_reacquires(self):
        link=TransponderLink(timed())
        for t,visible,expected in [(0,True,False),(.08,False,False),
                                   (.1,True,False),(.19,True,False),
                                   (.2,True,True),(.21,False,False),
                                   (.27,False,False),(.28,True,False),
                                   (.38,True,True)]:
            self.assertEqual(link.evaluate(1000,0,0,seconds=t,visible=visible)["reply_available"],expected)
    def test_loss_hold_never_delivers_invalid_reply(self):
        link=TransponderLink(timed())
        link.evaluate(1000,0,0,seconds=0)
        self.assertTrue(link.evaluate(1000,0,0,seconds=.1)["reply_available"])
        state=link.evaluate(1000,0,0,seconds=.11,visible=False)
        self.assertTrue(state["carrier_locked"])
        self.assertFalse(state["reply_available"])
        self.assertTrue(link.evaluate(1000,0,0,seconds=.12)["reply_available"])
    def test_power_loss_clears_lock_immediately(self):
        link=TransponderLink(timed())
        link.evaluate(1000,0,0,seconds=0)
        link.evaluate(1000,0,0,seconds=.1)
        link.config["powered"]=False
        self.assertFalse(link.evaluate(1000,0,0,seconds=.11)["carrier_locked"])
        link.config["powered"]=True
        self.assertFalse(link.evaluate(1000,0,0,seconds=.12)["reply_available"])
        self.assertTrue(link.evaluate(1000,0,0,seconds=.22)["reply_available"])
    def test_preview_cannot_start_or_reset_dwell(self):
        link=TransponderLink(timed())
        link.evaluate(1000,0,0,seconds=0,commit=False)
        self.assertIsNone(link.last_time)
        self.assertFalse(link.evaluate(1000,0,0,seconds=.1)["reply_available"])
        link.evaluate(1000,0,0,seconds=.15,visible=False,commit=False)
        self.assertTrue(link.evaluate(1000,0,0,seconds=.2)["reply_available"])
    def test_snapshot_copy_preserves_independent_timing(self):
        link=TransponderLink(timed())
        link.evaluate(1000,0,0,seconds=0)
        branch=copy.deepcopy(link)
        branch.evaluate(1000,0,0,seconds=.05,visible=False)
        self.assertTrue(link.evaluate(1000,0,0,seconds=.1)["reply_available"])
        self.assertFalse(branch.evaluate(1000,0,0,seconds=.1)["reply_available"])
    def test_invalid_timing_and_clock_rejected(self):
        for value in (-1,float("nan"),float("inf"),True):
            c=timed();c["timing"]["acquisition_seconds"]=value
            with self.assertRaises(ValueError):TransponderLink(c)
        link=TransponderLink(timed())
        for t in (None,-1,float("nan"),True):
            with self.assertRaises(ValueError):link.evaluate(1000,0,0,seconds=t)
        link.evaluate(1000,0,0,seconds=1)
        with self.assertRaises(ValueError):link.evaluate(1000,0,0,seconds=.5)
    def test_antenna_waits_for_link_then_its_own_dwell(self):
        c=coupled();c["transponder"]=timed()
        antenna=AntennaAcquisition(c)
        for t,expected in [(0,False),(.1,False),(.14,True),(.15,False),(.21,False),(.22,False),(.32,False),(.36,True)]:
            visible=t not in (.15,.21)
            self.assertEqual(antenna.update(t,[1,0,0],1000,visible,0),expected)
        self.assertFalse(antenna.snapshot()["flight_calibration_verified"])
    def test_legacy_link_remains_instantaneous(self):
        link=TransponderLink(transponder())
        self.assertTrue(link.evaluate(1000,0,0)["reply_available"])
        self.assertFalse(link.evaluate(1000,0,0,visible=False)["reply_available"])

if __name__=="__main__":unittest.main()
