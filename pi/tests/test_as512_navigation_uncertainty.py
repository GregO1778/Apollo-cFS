import itertools
import unittest
from unittest.mock import patch
from as512_navigation_uncertainty import in_navigation_frame
from test_saturn_reference_frames import fixture


class NavigationUncertaintyTests(unittest.TestCase):
    def test_transport_bounds_cover_all_source_box_corners(self):
        f = fixture(latitude_deg=28.608422, longitude_deg=-80.604133,
                    flight_azimuth_deg=91.503, semi_major_m=6378160.,
                    flattening=.0033528, earth_rate_rad_s=7.292115e-5,
                    grr_range_seconds=-16.96)
        for t in (161.2, 559.66, 712.65, 5000., 11917.64, 13347.6):
            with self.subTest(t=t):
                report = in_navigation_frame(t, f)
                record = report['source']['record']
                p, v = record['position_component_m'], record['velocity_component_m_s']
                nominal = f.to_navigation(t, [10000., -2000., 30000.], [100., 20., 500.], [0]*3)
                extrema = {'position_m': [0.]*3, 'velocity_m_s': [0.]*3}
                for signs in itertools.product((-1, 1), repeat=6):
                    perturbed = f.to_navigation(t,
                        [x+p*s for x,s in zip([10000., -2000., 30000.], signs)],
                        [x+v*s for x,s in zip([100., 20., 500.], signs[3:])], [0]*3)
                    for field in extrema:
                        for i in range(3):
                            error = abs(perturbed[field][i]-nominal[field][i])
                            extrema[field][i] = max(extrema[field][i], error)
                for field in extrema:
                    for actual, bound in zip(extrema[field], report['reconstruction_bounds'][field]):
                        self.assertAlmostEqual(actual, bound, delta=2e-8)
                self.assertEqual(report['reference_point'], 'IU')
                self.assertFalse(report['simulation_acceptance_budget'])

    def test_unreviewed_epochs_remain_rejected(self):
        for t in (0., 162., 600., 11000., 13400.):
            with self.subTest(t=t), self.assertRaises(ValueError):
                in_navigation_frame(t, fixture())

    def test_explicit_configuration_and_source_frame_required(self):
        with self.assertRaises(ValueError):
            in_navigation_frame(161.2, None)
        with patch('as512_navigation_uncertainty.at', return_value={'frame':'PACSS13'}):
            with self.assertRaises(ValueError):
                in_navigation_frame(161.2, fixture())

    def test_component_and_transport_terms_are_not_silently_omitted(self):
        r = in_navigation_frame(5000., fixture())['reconstruction_bounds']
        self.assertGreater(max(r['position_m']), 500.)
        self.assertGreater(max(r['velocity_m_s']), 1.)
        self.assertGreater(max(r['velocity_transport_m_s']), 0.)

if __name__ == '__main__':
    unittest.main()

