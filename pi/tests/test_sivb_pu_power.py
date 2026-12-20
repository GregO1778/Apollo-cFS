"""S-IVB power commands must change tank/impulse response, not just contacts."""
import copy
import math
import unittest
from saturn_mixture import MixtureControl
from saturn_propulsion import SaturnPropulsion, bench_configuration


def config():
    return dict(initial='high',high=dict(engine_thrust_n=1000.,engine_flow_kg_s=10.,mixture_ratio=5.5),low=dict(engine_thrust_n=800.,engine_flow_kg_s=8.,mixture_ratio=4.8),transition_s=.5,provenance='Synthetic qualification fixture',pu_power=dict(enabled=True,failed=False,provenance='GFP 035/077 combined PU supply commands; estimated retained target and fail-in-place actuator'))


class PuPowerTests(unittest.TestCase):
    def test_loss_freezes_position_and_recovery_has_no_jump(self):
        m=MixtureControl(config(),'SIVB');m.command(0o2,0);m.advance(.2)
        x=m.low_fraction;m.command(0o77,.2);m.advance(10)
        self.assertEqual(m.low_fraction,x)
        m.command(0o55,10);m.command(0o35,10)
        self.assertEqual(m.low_fraction,x)
        m.advance(10.5);self.assertAlmostEqual(m.low_fraction,x*math.exp(-1))

    def test_supply_failure_and_pneumatic_loss_independent(self):
        c=config();c['pu_power']['failed']=True;m=MixtureControl(c,'SIVB')
        m.command(0o2,0);m.command(0o35,0);m.advance(1)
        self.assertEqual(m.low_fraction,0)
        m.pu_power['failed']=False;m.advance(2,powered=False)
        self.assertEqual(m.low_fraction,0)
        m.set_power(False);m.advance(3);self.assertEqual(m.low_fraction,0)
        m.set_power(True);m.advance(3.5)
        self.assertAlmostEqual(m.low_fraction,1-math.exp(-1))

    def test_unconfigured_or_other_stage_does_not_claim_power(self):
        c=config();del c['pu_power']
        for stage in ('SII','SIVB'):
            m=MixtureControl(c,stage)
            self.assertFalse(m.command(0o35,0));self.assertFalse(m.command(0o77,0))
        with self.assertRaises(ValueError):MixtureControl(config(),'SII')

    def test_invalid_input_is_transactional_and_snapshot_isolated(self):
        m=MixtureControl(config(),'SIVB');before=m.snapshot()
        for t in (-1,.1,True,float('nan')):
            with self.assertRaises(ValueError):m.command(0o77,t)
            self.assertEqual(m.snapshot(),before)
        snap=m.snapshot();snap['pu_power']['enabled']=False
        self.assertTrue(m.pu_power['enabled'])
        for key,value in [('enabled',1),('failed',None),('provenance','')]:
            c=config();c['pu_power'][key]=value
            with self.assertRaises(ValueError):MixtureControl(c,'SIVB')

    def plant(self,enabled=True):
        c=bench_configuration();mc=config();mc['pu_power']['enabled']=enabled
        c['stages']['SIVB']['mixture_control']=mc
        p=SaturnPropulsion(c);s=p.stages['SIVB'];s['commands']=[True];s['fractions']=[1.]
        return p

    def test_original_selectors_change_fuel_oxidizer_and_impulse(self):
        results=[]
        for address in (0o77,0o35):
            p=self.plant();p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=address))
            t=168/2048000;p.advance(t)
            p.consume(dict(sequence=2,cycle=1,stage_mask=0o10000000,address=0o2))
            for i in range(1,26):p.advance(i*.02)
            s=p.stages['SIVB'];results.append((s['impulse'],s['fuel'],s['oxidizer']))
            self.assertNotIn('SIVB/'+format(address,'03o'),p.unmodeled)
            self.assertAlmostEqual(p.mass+p.released_mass+sum(x['burned'] for x in p.stages.values()),p.initial_mass,places=8)
        self.assertGreater(results[0][0],results[1][0])
        self.assertLess(results[0][1],results[1][1])
        self.assertLess(results[0][2],results[1][2])

    def test_unconfigured_plant_reports_unmodeled(self):
        p=SaturnPropulsion(bench_configuration())
        p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o77))
        self.assertEqual(p.unmodeled['SIVB/077'],1)

if __name__=='__main__':unittest.main()

