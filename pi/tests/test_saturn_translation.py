import math
import unittest
from saturn_translation import SaturnTranslation, bench_translation
from saturn_propulsion import bench_configuration
from saturn_propulsion_acceptance import advance_to


class SaturnTranslationTests(unittest.TestCase):
    def make(self, **changes):
        c=bench_translation();c.update(changes)
        return SaturnTranslation(bench_configuration(),c)

    def command(self,p,mask,address,cycle):
        advance_to(p,cycle*168/2048000)
        p.consume(dict(stage_mask=mask,address=address,cycle=cycle,sequence=p.sequence+1))

    def test_circular_orbit_independent_analytic_solution(self):
        r=2.e6;mu=1.e9;v=math.sqrt(mu/r);p=self.make(velocity_m_s=[0.,v,0.])
        advance_to(p,10.)
        angle=v/r*10
        expected=[r*math.cos(angle),r*math.sin(angle),0.]
        self.assertLess(math.dist(p.position,expected),1e-6)
        self.assertLess(abs(math.hypot(*p.velocity)-v),1e-10)

    def test_rocket_equation_against_consumed_mass(self):
        p=self.make(mu_m3_s2=1.e-20,velocity_m_s=[0.,0.,0.]);p.ground_ignite()
        m=p.mass;advance_to(p,1.)
        self.assertAlmostEqual(p.velocity[0],1000*math.log(m/p.mass),places=10)
        self.assertEqual(p.velocity[1:], [0.,0.])

    def test_original_selector_release_momentum_and_delayed_motion(self):
        p=self.make(mu_m3_s2=1.e-20)
        self.command(p,0o2000000,0o143,100)
        self.command(p,0o2000000,0o157,101)
        due=p.stages['SIC']['separation_due']
        advance_to(p,due)
        self.assertEqual(len(p.bodies),1)
        b=p.bodies[0];self.assertEqual(b['released_seconds'],due)
        self.assertEqual(b['mass_kg'],1000.)
        self.assertLess(max(abs(x) for x in p.release_records[0]['momentum_residual_kg_m_s']),1e-8)
        relative=b['velocity_m_s'][0]-p.velocity[0]
        self.assertAlmostEqual(relative,-10/1000-10/p.mass,places=12)
        advance_to(p,due+1)
        self.assertAlmostEqual(p.bodies[0]['position_m'][0]-p.position[0],relative,places=6)
        self.command(p,0o2000000,0o122,int(p.seconds*2048000/168)+1)
        self.assertEqual(len(p.bodies),1)

    def test_surface_failure_does_not_commit_coupled_state(self):
        p=self.make(position_m=[1000000.01,0.,0.],velocity_m_s=[-1.,0.,0.]);p.ground_ignite()
        mass=p.mass;position=p.position[:]
        with self.assertRaises(ValueError):p.advance(.02)
        self.assertEqual(p.seconds,0.);self.assertEqual(p.mass,mass);self.assertEqual(p.position,position)
        self.assertIsNotNone(p.fault)

    def test_failure_after_internal_release_rolls_back_entire_interval(self):
        import copy
        propulsion=bench_configuration();propulsion['stages']['SIC']['separation_delay_s']=.005
        translation=bench_translation()
        translation.update(position_m=[1000000.015,0.,0.],velocity_m_s=[-1.,0.,0.],
                           mu_m3_s2=1.e-20,
                           release_impulse_ns={'SIC':[0.,0.,0.],'SII':[0.,0.,0.],'SII_AFT':[0.,0.,0.]})
        p=SaturnTranslation(propulsion,translation)
        self.command(p,0o2000000,0o143,1)
        self.command(p,0o2000000,0o157,2)
        # Commanded release is due within this slice, before a later impact.
        before=copy.deepcopy(p.snapshot())
        with self.assertRaises(ValueError):p.advance(p.seconds+.02)
        after=p.snapshot();self.assertIsNotNone(after['fault'])
        after['fault']=before['fault']
        self.assertEqual(after,before)

    def test_required_configuration_and_finite_impulses(self):
        for changes in ({'thrust_direction':[2.,0.,0.]},{'provenance':''},
                        {'release_impulse_ns':{'SIC':[0,0,0]}},
                        {'velocity_m_s':[float('nan'),0,0]}):
            with self.assertRaises(ValueError):self.make(**changes)

    def test_refinement_converges_powered_position(self):
        values=[]
        for dt in (.02,.01,.005):
            p=self.make(mu_m3_s2=1.e-20);p.ground_ignite()
            for i in range(round(1/dt)):p.advance((i+1)*dt)
            values.append(p.position[0])
        self.assertLess(abs(values[2]-values[1]),abs(values[1]-values[0])*.4)

if __name__=='__main__':unittest.main()
