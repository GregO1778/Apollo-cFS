import copy,json,unittest
from pathlib import Path
from compare_saturn_record import compare
class ComparisonTests(unittest.TestCase):
    def setUp(self):self.r=json.loads((Path(__file__).parent/'fixtures/saturn-parking-record.json').read_text())
    def run_comparison(self,r=None,**changes):
        args=dict(frame='PACSS13',simulation_zero_range_seconds=-16.96,reference_used_as_forcing=False);args.update(changes)
        return compare(self.r if r is None else r,**args)
    def test_actual_record_residual_and_missing_phase_are_visible(self):
        r=self.run_comparison();self.assertEqual(r['missing'],['translunar_injection']);self.assertFalse(r['full_trajectory_validated'])
        self.assertAlmostEqual(r['comparisons'][0]['residual']['speed_m_s'],-51.43433431845642,places=8)
        self.assertAlmostEqual(r['comparisons'][0]['residual']['altitude_m'],1294.6769558526576,places=7)
    def test_wrong_clock_frame_or_forcing_is_rejected(self):
        for args in (dict(frame='PACSS10'),dict(simulation_zero_range_seconds=0),dict(reference_used_as_forcing=True)):
            with self.assertRaises(ValueError):self.run_comparison(**args)
    def test_failed_diagnostics_preserve_rejection_and_reference_checks(self):
        failed=dict(passed=False,error='platform limit',validation_context=self.r)
        with self.assertRaises(ValueError):self.run_comparison(failed)
        r=self.run_comparison(failed,failed_run_diagnostic=True)
        self.assertTrue(r['diagnostic_only']);self.assertFalse(r['run_healthy'])
        self.assertFalse(r['full_trajectory_validated']);self.assertEqual(r['run_error'],'platform limit')
        self.assertTrue(r['comparisons'])
        with self.assertRaises(ValueError):self.run_comparison(failed,failed_run_diagnostic=True,reference_used_as_forcing=True)
    def test_faulted_engine_and_displaced_mount_are_rejected(self):
        for field in ('failure','ACTF','mount','clock','gap'):
            r=copy.deepcopy(self.r)
            if field=='failure':r['state']['failure']=1
            elif field=='ACTF':r['state']['as512_navigation']['mode_code24']=8192
            elif field=='mount':r['trajectory_samples'][0]['offset_from_component_m'][0]+=1
            elif field=='clock':r['profile']['preflight_gmt_seconds']+=1
            else:r['trajectory_samples'][0]['seconds']-=2
            with self.assertRaises(ValueError):self.run_comparison(r)
