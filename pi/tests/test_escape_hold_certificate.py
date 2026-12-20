import unittest
from escape_hold_certificate import certificate,check


class HoldWitnessTests(unittest.TestCase):
    def test_single_possible_hold_without_violations(self):
        samples=[(0,[1,0,0]),(10,[1,0,0])]
        report=certificate(samples,0,10)
        self.assertFalse(report['excluded'])
        self.assertFalse(check(samples,report))

    def test_single_possible_hold_with_violation(self):
        samples=[(0,[1,0,0]),(10,[0,1,0])]
        report=certificate(samples,0,10)
        self.assertTrue(report['excluded'])
        self.assertTrue(check(samples,report))
        report['pairs'][0]['first']=-2
        with self.assertRaises(ValueError):
            check(samples,report)

    def test_endpoint_proof_does_not_cover_later_windows(self):
        samples=[(0,[1,0,0]),(10,[0,1,0]),(11,[0,1,0])]
        report=certificate(samples,0,11)
        self.assertFalse(report['excluded'])
        self.assertFalse(check(samples,report))
