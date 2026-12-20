from reference_surface import ReferenceSurface
import gzip,json,math,unittest
from pathlib import Path
from escape_mass import coupled,BurnGeometry
from saturn_escape import SaturnEscape
from rigid_body import RigidBody
from staging import ReleasedStage


class Vacuum:
    def air_state(self,p,v):return 0.,v


def bench():
    with gzip.open(Path(__file__).parent/'fixtures/early-crew-failure-20261113.json.gz') as stream:
        data=json.load(stream)
    release=next(x for x in data['releases'] if x['name']=='CM_ESCAPE')['mechanics']['released']
    c=coupled(data['escape']['configuration'])
    b=ReleasedStage('CM_ESCAPE',release['mass_kg'],release['position_m'],release['velocity_m_s'],
        0.,3.986032e14,6378166.,RigidBody(release['inertia_kg_m2'],release['body_to_inertial'],release['body_rate_rad_s']),surface=ReferenceSurface(6378166.,data['surface']['configuration']))
    g=BurnGeometry(coupled(c),b)
    # Constant specific tensors of the independent cylinder fixture.
    c['mass_properties']=dict(grains={},provenance=c.pop('grain_model')['provenance'])
    for name,cap,(arm,unit) in zip(('main','pitch'),g.capacity,g.grains):
        from rigid_body import parallel_axis
        shift=parallel_axis(1,arm)
        intrinsic=[[x-y for x,y in zip(a,b)] for a,b in zip(unit,shift)]
        c['mass_properties']['grains'][name]=dict(initial_mass_kg=cap,center_body_m=arm,inertia_per_kg_m2=intrinsic)
    return c,b


def flight(dt):
    c,b=bench()
    m=SaturnEscape(c)
    m.released=True
    m.release_seconds=0.
    for i in range(round(4/dt)):
        m.step_body(b,dt,Vacuum())
    return m,b


class MassTests(unittest.TestCase):
    def test_momentum_and_fixed_lines(self):
        c,b=bench()
        g=BurnGeometry(coupled(c),b)
        mass,x,I,sep,joint=g.state(1200,0)
        arm=5500*9/9629
        self.assertAlmostEqual(mass*x[0]+1200*arm,0)
        self.assertAlmostEqual(I[1][1]+mass*x[0]**2+1200*(arm**2+.75+.0225),g.wet[1][1])
        self.assertAlmostEqual(I[0][0]+1200*.045,g.wet[0][0])
        self.assertAlmostEqual(sep[0],9)
        self.assertEqual(g.torque([0,0,0],[1,2,3],[4,5,6]),[3,-6,3])
        self.assertAlmostEqual(joint[0]+x[0],g.origin[0])

    def test_off_axis_and_bounds(self):
        c,b=bench()
        c['pitch_motor']['lever_body_m']=[5.,.1,.2]
        g=BurnGeometry(coupled(c),b)
        mass,x,I,_,_=g.state(0,3)
        self.assertAlmostEqual(I[1][2],.06+mass*x[1]*x[2])
        for v in (-1,1201,float('nan')):
            with self.assertRaises(ValueError):g.state(v,0)
        c=coupled(c)
        c['grain_model']['main_radius_m']=100
        with self.assertRaises(ValueError):BurnGeometry(c,b)

    def test_failed_pair(self):
        c,b=bench()
        c['motor_failed']=c['pitch_motor']['failed']=True
        m=SaturnEscape(c)
        m.released=True
        m.release_seconds=0.
        m.step_body(b,.02,Vacuum())
        self.assertEqual(m.mass_properties.current['center_body_m'],[0.,0.,0.])
        self.assertEqual(b.mass,9629)
        self.assertEqual(m.impulse,0)

    def test_source_and_convergence(self):
        a,b=flight(.01)
        m,f=flight(.005)
        self.assertAlmostEqual(m.pitch.impulse,1750*4.4482216152605,places=6)
        self.assertAlmostEqual(m.impulse,1200*m.config['exhaust_m_s'],places=5)
        self.assertAlmostEqual(f.mass,9629-1200-8.9*.45359237)
        self.assertLess(math.dist(b.rigid.rate,f.rigid.rate),.001)
        self.assertLess(math.dist(b.velocity,f.velocity),.1)
        # Pitch motor drives -Y initially. The canted main thrust at
        # positive X relative to the retreating COM acts in +Y.
        c,start=bench()
        first=SaturnEscape(c)
        first.released=True
        first.release_seconds=0.
        first.step_body(start,.005,Vacuum())
        self.assertLess(start.rigid.rate[1],0)
        self.assertGreater(f.rigid.rate[1],0)
        j=m.jettison
        j.command(3.9)
        j.advance(f.seconds,0,True)
        tower=j.split(f,5500,f.seconds)
        self.assertAlmostEqual(tower.mass+f.mass,m.mass_properties.current['mass_kg'])
        for key in ['linear_momentum','angular_momentum_about_original_com']:
            self.assertLess(math.dist(j.record[key+'_before'],j.record[key+'_after']),1e-6)

