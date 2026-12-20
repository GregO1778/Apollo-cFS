import copy
import unittest
from cm_rendezvous_evidence import assess


def fixture():
    names = ['P51', 'P34_complete', 'residual_trim_40', 'P00_handoff',
             'ready_35_16_45', 'ready_35_06_81', 'P35_complete',
             'ready_41_16_85', 'residual_trim_41']
    load = dict(passed=True, actual=[1, 2], expected=[1, 2], update_request_cleared=True)
    return dict(passed=True, checks={'fixture': True},
                intercept=dict(vehicle_position_m=[3., 4., 0.], target=dict(position_m=[0., 0., 0.], velocity_m_s=[0., 0., 0.]),
                               vehicle_velocity_m_s=[.1, 0., 0.], miss_distance_m=5., relative_speed_m_s=.1,
                               no_maneuver_miss_distance_m=100., seconds=100.),
                plant=dict(position_m=[3., 4., 0.], velocity_m_s=[.1, 0., 0.], seconds=100., fault=None,
                           sps=dict(command=False, fuel_kg=200., oxidizer_kg=400.)),
                transitions=[dict(seconds=20., engine_on=True), dict(seconds=30., engine_on=False)],
                midcourse=dict(epoch_physical_s=40., csm_update=copy.deepcopy(load), target_update=copy.deepcopy(load),
                               lead_load=dict(committed=True, passed=True),
                               execution=dict(passed=True, residual_m_s=[.4, .4, .4], rows=[dict(channel31=0o37777, pulse_s=0.) for _ in range(3)])),
                samples=[dict(name=name, seconds=i) for i, name in enumerate(names)],
                output_frames=100, output_sha256='a'*64, source_sha256={'fixture.py': 'b'*64},
                historical_flight_validated=False, complete_csm_modeled=False)


class EvidenceTests(unittest.TestCase):
    def test_bounded_evidence_never_claims_historical_or_complete_rendezvous(self):
        result = assess(fixture())
        self.assertTrue(result['passed'], result)
        self.assertFalse(result['complete_rendezvous'])
        self.assertFalse(result['historical_validation'])

    def test_recomputes_geometry_instead_of_trusting_pass(self):
        r = fixture(); r['intercept']['miss_distance_m'] = 1.
        self.assertFalse(assess(r)['passed'])
        r = fixture(); r['intercept']['target']['position_m'] = [2000., 0., 0.]
        self.assertFalse(assess(r)['passed'])

    def test_rejects_unsettled_or_excessive_residual(self):
        r = fixture(); r['midcourse']['execution']['rows'][-1]['pulse_s'] = .1
        self.assertFalse(assess(r)['passed'])
        r = fixture(); r['midcourse']['execution']['residual_m_s'] = [.7, .7, .7]
        self.assertFalse(assess(r)['passed'])

    def test_rejects_bypassed_loads_or_missing_original_phase(self):
        r = fixture(); r['midcourse']['target_update']['actual'] = [9, 9]
        self.assertFalse(assess(r)['passed'])
        r = fixture(); r['samples'] = [s for s in r['samples'] if s['name'] != 'P35_complete']
        self.assertFalse(assess(r)['passed'])

    def test_rejects_state_reset_or_extra_burn(self):
        r = fixture(); r['plant']['position_m'] = [0., 0., 0.]
        self.assertFalse(assess(r)['passed'])
        r = fixture(); r['transitions'].append(dict(seconds=60., engine_on=True))
        self.assertFalse(assess(r)['passed'])

    def test_rejects_partial_nonfinite_and_overstated_evidence(self):
        for r in ({}, dict(passed=True), None):
            self.assertFalse(assess(r)['passed'])
        r = fixture(); r['intercept']['vehicle_position_m'][0] = float('nan')
        self.assertFalse(assess(r)['passed'])
        r = fixture(); r['historical_flight_validated'] = True
        self.assertFalse(assess(r)['passed'])
