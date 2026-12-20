import unittest
from validate_original_cfs import check_interval,validate_sample

def sample(name='LM',ticks=10,cycles=0,paused=1):
    return dict(computer=name,scheduler_ticks=ticks,cycles=cycles,paused=paused,fault=0,state={'cycles':cycles})

class Acceptance(unittest.TestCase):
    def test_pause_requires_frozen_engine_and_live_scheduler(self):
        check_interval(sample(),sample(ticks=110),False)
        with self.assertRaises(ValueError):check_interval(sample(),sample(ticks=110,cycles=1),False)
        with self.assertRaises(ValueError):check_interval(sample(),sample(),False)
    def test_running_accepts_instruction_rounding_but_rejects_wrong_clock(self):
        for name,cycles in [('LM',85333),('CM',85334),('AGS',1024000),('LVDC',12191)]:
            check_interval(sample(name,cycles=100,paused=0),sample(name,ticks=110,cycles=100+cycles,paused=0),True)
            with self.assertRaises(ValueError):
                check_interval(sample(name,paused=0),sample(name,ticks=110,cycles=cycles//2,paused=0),True)
    def test_missing_faulted_or_inconsistent_state_fails(self):
        for change in [{'fault':1},{'state':None},{'state':{'cycles':9}},{'cycles':True},{'state':{'cycles':0,'failure':1}}]:
            with self.assertRaises(ValueError):validate_sample({**sample(),**change})

if __name__=='__main__':unittest.main()
