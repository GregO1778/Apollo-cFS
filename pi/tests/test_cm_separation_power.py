import copy
import math
import itertools
import unittest
from cm_pyro_power import CmPyroPower
from csm_separation import CsmSeparation
from test_csm_separation_circuits import configured

RESPONSE=dict(threshold=.5,discharge_tau_s=.02,provenance='Explicit test engineering estimate')

def fixture(a=True,b=True,failed_a=False,failed_b=False):
    p,old=configured(a,b,failed_a,failed_b)
    return p,CsmSeparation(old.cm,distance_m=old.distance,delay_s=old.delay,
                          impulse_n_s=old.impulse,provenance=old.provenance,
                          circuits=old.circuits,power_response=RESPONSE)

def advance(p,s,end_ms):
    while round(p.seconds*1000)<end_ms:
        p=s.propagate(p,[],min(round(p.seconds*1000)+20,end_ms),1000.)
    return p

class SeparationPowerTests(unittest.TestCase):
    def test_latched_interval_fault_blocks_all_later_separation_mutations(self):
        p,s=fixture();s.command(p,1)
        with self.assertRaises(ValueError):s.propagate(p,[{'cycle': 'invalid'}],20,1000.)
        before=copy.deepcopy(s.__dict__)
        for operation in (lambda:s.command(p,2),lambda:s.finish(p),lambda:s.set_power(p,1,False)):
            with self.assertRaises(ValueError):operation()
            self.assertEqual(before['circuit_events'],s.circuit_events)
            self.assertEqual(before['fired'],s.fired)
            self.assertEqual(before['power'].snapshot(),s.power.snapshot())
            self.assertIsNone(s.released)

    def test_all_independent_power_and_igniter_failure_combinations(self):
        for a,b,fa,fb in itertools.product((False,True),repeat=4):
            p,s=fixture(a,b,fa,fb);s.command(p,1);s.command(p,2)
            p=advance(p,s,80)
            expected=.03 if b and not fb else .05 if a and not fa else None
            self.assertEqual(s.released is not None,expected is not None)
            if expected is not None:self.assertEqual(s.record['seconds'],expected)

    def test_nominal_exact_delay_independent_of_step_partition(self):
        for step in (1,10,20):
            p,s=fixture();s.command(p)
            for n in range(step,81,step):p=s.propagate(p,[],n,1000.)
            self.assertEqual(s.record['seconds'],.05)
            self.assertEqual(s.record['command']['circuit'],1)
            self.assertAlmostEqual(s.power.channels['1']['fired_at'],.05)

    def test_loss_of_both_supplies_prevents_release(self):
        p,s=fixture();s.command(p,1);s.command(p,2)
        p=s.propagate(p,[],20,1000.)
        for circuit in (1,2):s.set_power(p,circuit,False)
        charge=s.power.channels['1']['charge']
        p=advance(p,s,100)
        self.assertIsNone(s.released);self.assertIsNone(s.due)
        self.assertLess(s.power.channels['1']['charge'],charge)

    def test_restoration_matches_independent_exponential_solution(self):
        p,s=fixture(b=False);s.command(p)
        p=s.propagate(p,[],20,1000.);s.set_power(p,1,False)
        p=s.propagate(p,[],40,1000.);s.set_power(p,1,True)
        tau=.05/math.log(2)
        retained=(1-math.exp(-.02/tau))*math.exp(-.02/.02)
        expected=.04-tau*math.log((1-.5)/(1-retained))
        self.assertAlmostEqual(s.due,expected,places=14)
        p=advance(p,s,120)
        self.assertAlmostEqual(s.power.channels['1']['fired_at'],expected,places=14)
        self.assertEqual(s.record['seconds'],math.ceil(expected*1000)/1000)
        self.assertIsNone(p.sps)

    def test_backup_survives_primary_supply_loss(self):
        p,s=fixture();s.command(p,1);s.command(p,2)
        p=s.propagate(p,[],20,1000.);s.set_power(p,1,False)
        p=advance(p,s,80)
        self.assertEqual(s.record['seconds'],.03)
        self.assertEqual(s.record['command']['circuit'],2)
        self.assertIsNone(s.power.channels['1']['fired_at'])

    def test_initially_unpowered_held_contact_and_failed_igniter(self):
        p,s=fixture(False,False);s.command(p)
        p=s.propagate(p,[],20,1000.);s.set_power(p,1,True)
        p=advance(p,s,100)
        self.assertEqual(s.record['seconds'],.07)
        p,s=fixture(failed_a=True,b=False);s.command(p)
        p=advance(p,s,100)
        self.assertIsNone(s.released)

    def test_failed_physical_boundary_does_not_commit_energy_or_release(self):
        p,s=fixture();s.command(p);p=advance(p,s,40);before=s.power.snapshot();vehicle=p.snapshot()
        with self.assertRaises(ValueError):s.propagate(p,[dict(sequence=99,cycle=55,address=5,value=0)],60,1000.)
        self.assertEqual(s.power.snapshot(),before);self.assertEqual(p.snapshot(),vehicle)
        self.assertIsNone(s.released);self.assertIsNotNone(s.fault)

    def test_fired_state_irreversible_and_duplicate_contacts_idempotent(self):
        p,s=fixture();s.command(p);s.command(p)
        self.assertEqual(len(s.power.events),1)
        p=advance(p,s,60)
        before=s.power.snapshot()
        with self.assertRaises(ValueError):s.set_power(p,1,False)
        self.assertEqual(before,s.power.snapshot())
        power=copy.deepcopy(s.power);power.set_power(1,False,power.seconds);power.advance(10.)
        self.assertEqual(power.channels['1']['fired_at'],.05)

    def test_invalid_response_and_off_boundary_change_leave_state_unchanged(self):
        p,s=fixture();before=s.power.snapshot()
        with self.assertRaises(ValueError):s.power.set_power(1,False,.01)
        self.assertEqual(before,s.power.snapshot())
        for threshold in (0,1,float('nan')):
            with self.assertRaises(ValueError):CmPyroPower(s.circuits,dict(RESPONSE,threshold=threshold))
