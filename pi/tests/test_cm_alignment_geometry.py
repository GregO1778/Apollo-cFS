import math, unittest
from cm_star_alignment import conditioned_stars, optical_counts, procedure
from lm_star_alignment import STARS


class AlignmentGeometryTests(unittest.TestCase):
    def test_well_conditioned_catalog_pair_without_trajectory_inputs(self):
        stars=conditioned_stars()
        self.assertEqual([x[0] for x in stars],[8,35])
        condition=lambda pair:math.sqrt(1-sum(a*b for a,b in zip(pair[0][1],pair[1][1]))**2)
        self.assertGreater(condition(stars),.88)
        self.assertGreater(condition(stars),1.5*condition(STARS))
        p=procedure(stars);self.assertGreater(p['duration'],100)
        self.assertTrue(all(e['action'] in ('input','optics_batch') for e in p['events']))

    def test_original_default_fixture_preserved(self):
        self.assertEqual(procedure(),procedure(STARS))
