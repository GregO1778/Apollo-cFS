import json
from pathlib import Path
import unittest
from as512_f1_flight_thrust import configure


class FlightThrustTests(unittest.TestCase):
    def test_independent_endpoints_inventory_and_reported_tail_impulses(self):
        source=json.loads((Path(__file__).parents[1]/'scenarios/as512-estimate-v12/vehicle_config.json').read_text())
        result,report=configure(source)
        a=source['propulsion']['stages']['SIC'];b=result['propulsion']['stages']['SIC']
        self.assertEqual(a['fuel_kg'],b['fuel_kg']);self.assertEqual(a['oxidizer_kg'],b['oxidizer_kg'])
        self.assertEqual([e['engine_flow_kg_s'] for e in a['engines']],[e['engine_flow_kg_s'] for e in b['engines']])
        self.assertAlmostEqual(sum(e['engine_thrust_n'] for e in b['engines']),34.5e6)
        vacuum=[e['engine_thrust_n']+e['nozzle']['exit_area_m2']*101325. for e in b['engines']]
        self.assertAlmostEqual(sum(vacuum),40.2e6)
        i=b['center_engine_index']
        self.assertAlmostEqual(vacuum[i]*b['engines'][i]['fall_s']/4.4482216152605,669632.)
        self.assertAlmostEqual(sum(v*e['fall_s'] for j,(v,e) in enumerate(zip(vacuum,b['engines'])) if j!=i)/4.4482216152605,2593423.)
        self.assertFalse(report['reference_trajectory_used'])
