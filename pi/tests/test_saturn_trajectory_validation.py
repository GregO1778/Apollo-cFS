import copy
import unittest

from saturn_mission_reference import frames
from saturn_trajectory_validation import PHASES, compare, coverage, interpolate


def fixtures():
    # Analytic synthetic fixed-Earth point, not historical flight evidence.
    times = sorted(set([t for pair in PHASES.values() for t in pair] +
                       [float(t) for t in range(0, 13348, 100)]))
    reference = dict(schema_version=1, frame='PACSS10', reference_point='IU',
                     range_time_zero_utc='1972-12-07T05:33:00Z', grr_range_seconds=-16.96,
                     provenance='Synthetic fixed-point test, not historical data',
                     source_sha256='0'*64, transcription_provenance='Analytic test fixture', samples=[])
    run = dict(reference, frame='PACSS13', reference_used_as_forcing=False,
               execution_complete=True, faults=[], samples=[])
    transform = frames()
    for t in times:
        row = dict(range_seconds=t, position_m=[111.65, 0., 0.], velocity_m_s=[0., 0., 0.])
        reference['samples'].append(row)
        state = transform.to_navigation(t, row['position_m'], row['velocity_m_s'], [0., 0., 0.])
        run['samples'].append({key: state[key] for key in row})
    budget = dict(provenance='Numerical test tolerance only', phases={name: dict(
        maximum_run_gap_s=101., maximum_reference_gap_s=101.,
        position_limit_m=[1e-7]*3, velocity_limit_m_s=[1e-10]*3) for name in PHASES})
    return run, reference, budget


class TrajectoryValidationTests(unittest.TestCase):
    def test_source_uncertainties_preserve_frame_and_gaps(self):
        from as512_trajectory_uncertainty import at
        self.assertEqual(at(161.2)['record']['position_component_m'], 70.)
        self.assertEqual(at(559.66)['record']['velocity_component_m_s'], .7)
        self.assertEqual(at(5000.)['record']['radius_m'], 300.)
        value = at(12000.)
        self.assertEqual(value['frame'], 'PACSS10')
        self.assertEqual(value['record']['velocity_component_m_s'], 2.)
        self.assertFalse(value['simulation_acceptance_budget'])
        for t in (0., 161.3, 700., 11000., 14000.):
            with self.assertRaises(ValueError): at(t)

    def test_all_phases_and_transport_velocity(self):
        report = compare(*fixtures())
        self.assertTrue(report['trajectory_comparison_passed'])
        self.assertEqual(set(report['phases']), set(PHASES))
        self.assertFalse(report['full_flight_validated'])
        self.assertFalse(report['flight_calibration_verified'])

    def test_intervening_error_fails_even_if_endpoints_match(self):
        run, reference, budget = fixtures()
        row = next(r for r in run['samples'] if r['range_seconds'] == 5000.)
        row['position_m'][1] += 1000.
        report = compare(run, reference, budget)
        self.assertFalse(report['trajectory_comparison_passed'])
        self.assertFalse(report['phases']['parking_orbit']['passed'])
        self.assertTrue(report['phases']['restart_and_injection']['passed'])

    def test_excursion_between_reference_samples_is_checked(self):
        run, reference, budget = fixtures()
        t = 5050.
        state = frames().to_navigation(t, [111.65, 1000., 0.], [0., 0., 0.], [0., 0., 0.])
        run['samples'].append({key: state[key] for key in ('range_seconds', 'position_m', 'velocity_m_s')})
        run['samples'].sort(key=lambda row: row['range_seconds'])
        report = compare(run, reference, budget)
        self.assertFalse(report['trajectory_comparison_passed'])
        row = next(r for r in report['phases']['parking_orbit']['comparisons'] if r['range_seconds'] == t)
        self.assertFalse(row['passed'])
        self.assertAlmostEqual(row['residuals']['position_m'][1], 1000., places=6)

    def test_phase_boundaries_are_always_checked(self):
        run, reference, budget = fixtures()
        reference['samples'] = [r for r in reference['samples'] if r['range_seconds'] != 712.65]
        report = compare(run, reference, budget)
        for phase in ('ascent', 'parking_orbit'):
            self.assertTrue(any(r['range_seconds'] == 712.65 for r in report['phases'][phase]['comparisons']))

    def test_velocity_errors_fail_independently(self):
        run, reference, budget = fixtures()
        run['samples'][-2]['velocity_m_s'][0] += 1.
        self.assertFalse(compare(run, reference, budget)['trajectory_comparison_passed'])

    def test_sparse_checkpoint_set_does_not_pass_full_coverage(self):
        run, reference, budget = fixtures()
        reference['samples'] = [reference['samples'][0], reference['samples'][-1]]
        result = compare(run, reference, budget)
        self.assertFalse(result['trajectory_comparison_passed'])
        self.assertTrue(all(not r['passed'] for r in result['phases'].values()))

    def test_recording_gaps_and_missing_tail_rejected(self):
        for kind in ('gap', 'tail'):
            run, reference, budget = fixtures()
            run['samples'] = [r for r in run['samples'] if
                              not (1000 < r['range_seconds'] < 2000) ] if kind == 'gap' else run['samples'][:-2]
            result = compare(run, reference, budget)
            self.assertFalse(result['trajectory_comparison_passed'])

    def test_wrong_frame_point_clock_and_epoch_rejected(self):
        for key, value in [('frame', 'PACSS10'), ('reference_point', 'COM'),
                           ('range_time_zero_utc', '1972-12-07T00:00:00Z'), ('grr_range_seconds', 0.)]:
            run, reference, budget = fixtures()
            run[key] = value
            with self.assertRaisesRegex(ValueError, key): compare(run, reference, budget)

    def test_halt_and_replay_cannot_qualify(self):
        for key, value in [('execution_complete', False), ('faults', ['LE50']), ('reference_used_as_forcing', True)]:
            run, reference, budget = fixtures(); run[key] = value
            with self.assertRaises(ValueError): compare(run, reference, budget)

    def test_nonmonotone_or_nonfinite_samples_rejected(self):
        for kind in ('time', 'position', 'velocity'):
            run, reference, budget = fixtures()
            if kind == 'time': run['samples'][1]['range_seconds'] = run['samples'][0]['range_seconds']
            else: run['samples'][1]['position_m' if kind == 'position' else 'velocity_m_s'][0] = float('nan')
            with self.assertRaises(ValueError): compare(run, reference, budget)

    def test_all_phase_budgets_and_positive_limits_required(self):
        for kind in ('phase', 'limit', 'gap'):
            run, reference, budget = fixtures()
            if kind == 'phase': budget['phases'].pop('ascent')
            elif kind == 'limit': budget['phases']['ascent']['position_limit_m'][0] = 0.
            else: budget['phases']['ascent']['maximum_run_gap_s'] = float('inf')
            with self.assertRaises(ValueError): compare(run, reference, budget)

    def test_interpolation_exact_linear_and_no_extrapolation(self):
        rows = [dict(range_seconds=t, position_m=[t, 2*t, 3*t], velocity_m_s=[1., 2., 3.]) for t in (0., 1.)]
        self.assertEqual(interpolate(rows, [0., 1.], .25, 1.)['position_m'], [.25, .5, .75])
        for t, gap in [(-.1, 1.), (1.1, 1.), (.5, .1)]:
            with self.assertRaises(ValueError): interpolate(rows, [0., 1.], t, gap)


if __name__ == '__main__': unittest.main()
