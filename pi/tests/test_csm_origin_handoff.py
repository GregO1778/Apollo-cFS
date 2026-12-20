import copy,math,unittest
from csm_origin_handoff import transfer
from ephemeris_gravity import EphemerisGravity
from csm_rcs_vehicle import CsmRcsVehicle
from csm_control_acceptance import configuration


def fixture():
    moon=4.9028e12;earth=3.986e14;r=384400000.;a=-(moon+earth)/r**2
    def field(mu,radius,name,other,sign):
        e=dict(frame='Shared synthetic inertial axes',epoch='Simulation zero',provenance='Two-body local Taylor engineering fixture',bodies=[dict(name=name,mu_m3_s2=other,records=[dict(seconds=t,position_m=[sign*(r+.5*a*t*t),0.,0.],velocity_m_s=[sign*a*t,0.,0.]) for t in (0.,1.)])])
        return EphemerisGravity(mu,radius,None,e)
    old=field(moon,1737400.,'Earth',earth,1);new=field(earth,6378166.,'Moon',moon,-1)
    c=configuration();c.update(mu_m3_s2=moon,radius_m=1737400.,gravity=None,position_m=[2e6,0.,0.],velocity_m_s=[0.,1500.,0.],third_body_ephemeris=old.ephemeris)
    p=CsmRcsVehicle(c)
    args=dict(origin_position_m=[r,0.,0.],origin_velocity_m_s=[0.,0.,0.],origin_acceleration_m_s2=[a,0.,0.],frame_basis='Same nonrotating axes and simulation epoch',acceleration_tolerance_m_s2=1e-12,gradient_tolerance_s2=1e-18)
    return p,new,args

class OriginTransferTests(unittest.TestCase):
    def test_two_body_force_gradient_and_all_retained_state(self):
        p,g,args=fixture();before=p.snapshot();q,r=transfer(p,g,**args)
        self.assertEqual(before,p.snapshot());self.assertLess(r['acceleration_error_m_s2'],1e-12)
        for k in ('body','rcs','navigation'):
            self.assertEqual(getattr(p,k).snapshot(),getattr(q,k).snapshot())
        self.assertEqual(p.seconds,q.seconds);self.assertEqual(p.words,q.words)
        self.assertEqual(q.position,[p.position[i]-args['origin_position_m'][i] for i in range(3)])
        self.assertIsNot(p.navigation,q.navigation)
    def test_inconsistent_acceleration_or_gravity_rejected_atomically(self):
        for kind in ('acceleration','gravity','surface','coverage','epoch','frame','external_load'):
            p,g,args=fixture();before=p.snapshot()
            if kind=='acceleration':args['origin_acceleration_m_s2']=[1.,0.,0.]
            elif kind=='gravity':g.mu*=2
            elif kind=='surface':args['origin_position_m']=p.position[:]
            elif kind in ('epoch','frame'):g.ephemeris[kind]='incompatible'
            elif kind=='external_load':p.external_wrench={};before=p.snapshot()
            else:p.seconds=2;before=p.snapshot()
            with self.assertRaises(ValueError):transfer(p,g,**args)
            self.assertEqual(before,p.snapshot())
    def test_no_fictitious_imu_impulse_and_continuous_free_fall(self):
        p,g,args=fixture();q,_=transfer(p,g,**args);p.step(.02);q.step(.02)
        self.assertEqual(p.navigation.pipa,q.navigation.pipa)
        t=.02;origin=[args['origin_position_m'][i]+.5*args['origin_acceleration_m_s2'][i]*t*t for i in range(3)]
        self.assertLess(math.dist(p.position,[q.position[i]+origin[i] for i in range(3)]),1e-6)
        self.assertLess(math.dist(p.velocity,[q.velocity[i]+args['origin_acceleration_m_s2'][i]*t for i in range(3)]),1e-8)

if __name__=='__main__':unittest.main()
