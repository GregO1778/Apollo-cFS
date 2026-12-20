import unittest
from test_sivb_tank_vents import config
from sivb_tank_vents import SivbTankVents
from sivb_lox_pressure import estimate
from saturn_propulsion import SaturnPropulsion,bench_configuration


class GasReturnTests(unittest.TestCase):
    def model(self,target=300000.):
        return dict(config(),engine_return=dict(max_kg_s=.41,temperature_k=90.,
                    target_pa=target,provenance='Regulation fixture'))

    def test_limits(self):
        m=SivbTankVents(self.model())
        self.assertEqual(m.engine_return(0,1),0)
        self.assertAlmostEqual(m.engine_return(.01,1),.0041)
        self.assertEqual(m.engine_return(1,.001),.001)
        m.engine_return(1,1)
        self.assertAlmostEqual(m.pressure,300000.,places=4)
        self.assertAlmostEqual(m.gas-2,m.returned_kg)
        with self.assertRaises(ValueError):m.engine_return(-1,10)
        with self.assertRaises(ValueError):SivbTankVents(self.model(float('nan')))

    def test_isolated_balance(self):
        c=bench_configuration()
        s=c['stages']['SIVB']
        s['lox_pressure']=estimate(s['oxidizer_kg'])
        s['tank_vents']=dict(self.model(),initial_fuel_kg=s['fuel_kg'])
        p=SaturnPropulsion(c)
        stage=p.stages['SIVB']
        stage['commands']=[True]
        stage['starts']=1
        for k in range(1,51):
            p.advance(k*.02,0)
            self.assertAlmostEqual(p.mass+p.external_consumed_mass+sum(x['burned'] for x in p.stages.values()),p.initial_mass,places=7)
        self.assertGreater(stage['tank_vents'].returned_kg,0)
