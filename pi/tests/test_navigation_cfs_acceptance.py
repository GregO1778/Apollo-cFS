import copy
import unittest
from unittest.mock import patch
from navigation_cfs_acceptance import build,execute,assess,compare,rejected_inputs
from agc_initialization_profiles import diagnostics


class RejectionBridge:
    def __init__(self,mutate=False):
        self.closed=False;self.mutate=mutate
        self.states={n:dict(paused=1,fault=0,cycles=0,command_count=0,rejected_commands=0,
                            state={'clock_words':[0,0]}) for n in ('LM','CM','AGS','LVDC')}
    def wait(self,predicate):assert predicate()
    def command(self,name,action,address,value):
        s=self.states[name];s['command_count']+=1;s['rejected_commands']+=1
        if self.mutate:s['state']['clock_words'][0]=1
        raise ValueError('Rejected input')
    def close(self):self.closed=True


class NavigationCfsAcceptanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bundle=build();cls.report=execute(native=True)
        if not cls.report['passed']:raise AssertionError(cls.report.get('error',cls.report))

    def test_complete_native_sequence(self):
        r=self.report
        self.assertEqual(len(r['checks']),282)
        self.assertEqual(r['acceptance']['loaded_words'],64)
        self.assertEqual(len(r['acceptance']['clock_checks']),48)
        self.assertEqual(len(r['acceptance']['program_returns']),12)
        self.assertTrue(all(c['passed'] for c in r['acceptance']['clock_checks']))
        self.assertFalse(r['full_navigation_initialization_validated'])
        self.assertEqual(r['acceptance']['quarantined_blocks'],
                         [])

    def test_clock_assessment_detects_wrong_epoch(self):
        r=copy.deepcopy(self.report);case=self.bundle['cases'][0]
        o=next(o for o in r['observations'] if o['at']==case['after'])
        o['computers'][case['computer']]['state']['pgns_initialization']['tephem_words'][2]+=1
        self.assertFalse(assess(r,self.bundle)['passed'])

    def test_comparison_requires_same_procedure_and_all_checkpoints(self):
        self.assertEqual(compare(self.report,self.report)['computer_checkpoints'],52)
        for mutation in (
                lambda r:r.update(procedure_sha256='wrong'),
                lambda r:r['observations'].pop(),
                lambda r:r['observations'][0]['computers']['CM']['state']['pgns_initialization'].update(reference_matrix_valid=1),
                lambda r:r.update(passed=False)):
            r=copy.deepcopy(self.report);mutation(r)
            with self.assertRaises(ValueError):compare(self.report,r)

    def test_readback_profiles_use_correct_image_addresses(self):
        def read(bank,offset):return bank*0o400+offset
        for program,libration,landing,count in [('Luminary210',0o2012,0o2020,4),
                                               ('Artemis072',0o2011,0o2025,6)]:
            d=diagnostics(program,read)
            self.assertEqual(d['clock_words'],[0o24,0o25])
            self.assertEqual(d['tephem_words'],list(range(0o1706,0o1711)))
            self.assertEqual(d['earth_orientation_words'],list(range(0o1711,0o1711+count)))
            self.assertEqual(d['libration_words'],list(range(libration,libration+6)))
            self.assertEqual(d['landing_site_words'],list(range(landing,landing+6)))

    def test_cfs_rejection_requires_unchanged_engine_and_closes_bridge(self):
        bridge=RejectionBridge()
        self.assertEqual(len(rejected_inputs(lambda:bridge)['cases']),4)
        self.assertTrue(bridge.closed)
        bridge=RejectionBridge(mutate=True)
        with self.assertRaises(ValueError):rejected_inputs(lambda:bridge)
        self.assertTrue(bridge.closed)

    def test_source_failure_precedes_any_cfs_command(self):
        with patch('navigation_cfs_acceptance.verify',side_effect=ValueError('bad source')),patch('cfs_procedure.run') as run:
            with self.assertRaises(ValueError):execute()
            run.assert_not_called()

    def test_checkpoint_capture_flag_is_strict(self):
        from cfs_procedure import run
        with patch('cfs_procedure.Bridge') as bridge:
            with self.assertRaises(ValueError):run(self.bundle['procedure'],bridge_factory=bridge,capture_checkpoints=1)
            bridge.assert_not_called()


if __name__=='__main__':unittest.main()
