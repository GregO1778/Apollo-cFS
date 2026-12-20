import math
import unittest
from cm_entry_initial_state import initial_state


class EntryStateTests(unittest.TestCase):
    def test_independent_conic_invariants(self):
        mu=3.986032e14; radius=6378166.;r=initial_state(mu,radius)
        position=r['position_m'];v=r['velocity_m_s'];r0=math.hypot(*position);ri=radius+120000.
        self.assertAlmostEqual(sum(x*x for x in v)/2-mu/r0,11000.**2/2-mu/ri,delta=1e-7)
        self.assertAlmostEqual(r0*v[0],ri*11000.*math.cos(math.radians(-6.5)),delta=1e-4)
        self.assertLess(sum(x*y for x,y in zip(position,v)),0.)
        self.assertFalse(r['historical_initial_state'])

    def test_rejects_impossible_initializations(self):
        for kwargs in (dict(start_altitude=1000),dict(interface_fpa_deg=1),dict(mu=-1),dict(interface_speed=float('nan'))):
            args=dict(mu=3.986032e14,radius=6378166.);args.update(kwargs)
            with self.assertRaises(ValueError):initial_state(**args)
