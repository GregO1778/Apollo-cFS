import unittest
from agc_clock_initialization import clock_keys,native_acceptance

class OriginalClockTests(unittest.TestCase):
    def test_reject_unrepresentable_or_ambiguous_updates(self):
        for value in (True,1.2,1<<28,-(1<<28),'10'):
            with self.assertRaises(ValueError):clock_keys(value)
        with self.assertRaises(ValueError):clock_keys(1,liftoff=1)
        with self.assertRaises(ValueError):clock_keys(1,commit=1)

    def test_original_lm_correlated_clock_updates(self):
        self.assertTrue(native_acceptance('Luminary210')['passed'])

    def test_original_cm_correlated_clock_updates(self):
        self.assertTrue(native_acceptance('Artemis072')['passed'])

if __name__=='__main__':unittest.main()
