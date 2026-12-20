import unittest,math
from saturn_mission_estimate import configuration
from saturn_flight import SaturnFlight
from saturn_mission_reference import mission,frames


class MissionEstimateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.model=configuration()

    def test_mass_budget_reconciles_units_without_inventing_unreadable_digits(self):
        plant=SaturnFlight(self.model['vehicle_config'])
        self.assertAlmostEqual(plant.propulsion.mass,2961858.)
        self.assertEqual(self.model['mass_reconciliation']['difference_kg'],-2.)
        self.assertEqual(self.model['mass_reconciliation']['status'],'cross_unit_reconciled_with_rounding')
        self.assertAlmostEqual(plant.propulsion.stages['SIC']['fuel'],649508.)
        self.assertAlmostEqual(plant.propulsion.stages['SIC']['oxidizer'],1503385.)
        ref=self.model['mass_reconciliation']['reference']
        self.assertLess(abs(ref['published']['sic_total_lbm']*.45359237-ref['published']['sic_total_kg']),.1)
        self.assertEqual(ref['derived']['oxidizer_in_tank_kg']+sum(ref['published']['sic_other_inventory_kg'].values()),ref['published']['sic_total_kg'])
        self.assertGreater(plant.body.inertia[1][1],1e8)

    def test_actual_iu_reference_point_and_earth_rotation(self):
        p=SaturnFlight(self.model['vehicle_config']);n=self.model['navigation_config']
        point=p.point_state(n['component'],n['offset_m']);target=self.model['initial_iu']
        for a,b in zip(point['position_m'],target['position_m']):self.assertAlmostEqual(a,b,places=8)
        for a,b in zip(point['velocity_m_s'],target['velocity_m_s']):self.assertAlmostEqual(a,b,places=8)
        self.assertAlmostEqual(p.surface.height(point['position_m']),mission()['iu_height_m'],places=6)

    def test_f1_values_are_published_anchor_not_synthetic_thrust(self):
        p=self.model['vehicle_config']['propulsion'];e=p['stages']['SIC']['engines']
        self.assertEqual(len(e),5)
        self.assertAlmostEqual(e[0]['engine_thrust_n'],1516000*4.4482216152605)
        self.assertGreater(sum(x['engine_thrust_n'] for x in e),3e7)
        self.assertEqual(p['stages']['SIC']['center_engine_index'],4)

    def test_estimates_and_qualification_are_explicit(self):
        m=self.model
        self.assertEqual(m['reconstruction_status'],'starting_estimate_not_calibrated')
        self.assertFalse(m['flight_calibration_verified'])
        self.assertGreaterEqual(len(m['assumptions']['estimated']),8)
        self.assertTrue(m['assumptions']['unimplemented'])
        self.assertIn('No trajectory measurements used',m['assumptions']['validation_policy'])

    def test_configuration_is_reproducible_without_shared_mutation(self):
        another=configuration();another['vehicle_config']['propulsion']['stages']['SIC']['engines'][0]['engine_thrust_n']=0
        self.assertGreater(self.model['vehicle_config']['propulsion']['stages']['SIC']['engines'][0]['engine_thrust_n'],0)
        self.assertEqual(configuration(),self.model)

    def test_aps_inventory_split_preserves_launch_mass_and_iu_state(self):
        m=configuration(aps=True,controller_gains=(.5,.7));p=SaturnFlight(m['vehicle_config']);nav=m['navigation_config']
        self.assertAlmostEqual(p.propulsion.mass,2961858.,places=7)
        self.assertAlmostEqual(m['mass_reconciliation']['component_sum_kg'],2961858.,places=7)
        self.assertAlmostEqual(p.propulsion.ullage.mass,(203.8+126.1+203.6+126.1)*.45359237)
        point=p.point_state(nav['component'],nav['offset_m'])
        for key in ('position_m','velocity_m_s'):
            for a,b in zip(point[key],m['initial_iu'][key]):self.assertAlmostEqual(a,b,places=7)
        self.assertFalse(m['flight_calibration_verified'])
        self.assertIn('APS separate',m['assumptions']['unimplemented'][0])

    def test_invalid_candidate_controls_rejected(self):
        for value in (True,[0,1],[1,float('nan')],[1],[-1,2]):
            with self.assertRaises(ValueError):configuration(controller_gains=value)
        with self.assertRaises(ValueError):configuration(aps=1)

    def test_mixture_and_start_estimates_are_portable_explicit_and_mass_neutral(self):
        from saturn_flight import SaturnFlight
        base=configuration(aps=True,controller_gains=(.5,.7))
        result=configuration(aps=True,mixture=True,start_preparation=True,controller_gains=(.5,.7))
        self.assertEqual(SaturnFlight(base['vehicle_config']).properties['mass'],SaturnFlight(result['vehicle_config']).properties['mass'])
        self.assertIn('sii_mixture_reference',result)
        self.assertEqual(result['vehicle_config']['propulsion']['stages']['SII']['mixture_control']['initial'],'low')
        self.assertIn('start_preparation',result['vehicle_config']['propulsion'])
        with self.assertRaises(ValueError):configuration(start_preparation=True)


if __name__=='__main__':unittest.main()
