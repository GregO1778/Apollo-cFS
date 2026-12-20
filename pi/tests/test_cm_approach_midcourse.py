import unittest
from types import SimpleNamespace
from unittest.mock import patch
from cm_approach_midcourse import execute

class MidcourseControlTests(unittest.TestCase):
    def setup_case(self,program='00'):
        contacts=[]
        computer=SimpleNamespace(status=lambda:{'dsky':{'program':program}},lib=SimpleNamespace(cpu_input=lambda a,v:contacts.append((a,v))))
        vehicle=SimpleNamespace(seconds=0.,position=[1.,0.,0.],velocity=[0.,1.,0.],body=SimpleNamespace(attitude=[1.,0.,0.,0.]),rcs=SimpleNamespace(fuel=100.),sps=SimpleNamespace(command=False),fault=None,config={})
        vehicle.snapshot=lambda:dict(seconds=vehicle.seconds,mass_kg=10000.)
        def advance(dt):vehicle.seconds+=dt
        return computer,vehicle,advance,contacts
    def test_five_fresh_neutral_predictions_required(self):
        c,p,advance,contacts=self.setup_case()
        with patch('cm_approach_midcourse.transfer',return_value=dict(first_delta_m_s=[.04,0.,0.])) as solve:
            result=execute(c,p,advance,lambda t:None,1200.)
        self.assertTrue(result['passed']);self.assertEqual(5,solve.call_count);self.assertEqual(5.,p.seconds)
        self.assertTrue(all(word==0o37777 for _,word in contacts));self.assertEqual([1.,0.,0.],p.position)
    def test_small_correction_uses_short_pulses_without_limit_cycle(self):
        c,p,_,contacts=self.setup_case();durations=[];direction=[0]
        def solve(*args):return dict(first_delta_m_s=[.1-p.velocity[0],0.,0.])
        def choose(v,target,q,deadband):
            direction[0]=1 if target[0]>v[0] else -1
            return dict(channel31=1)
        def advance(dt):
            durations.append(dt)
            if contacts[-1][1]!=0o37777:p.velocity[0]+=.2*direction[0]*dt
            p.seconds+=dt
        with patch('cm_approach_midcourse.transfer',side_effect=solve),patch('cm_approach_midcourse.braking_input',side_effect=choose):
            result=execute(c,p,advance,lambda t:None,1200.)
        self.assertTrue(result['passed']);self.assertLess(abs(.1-p.velocity[0]),.05)
        self.assertEqual([.2,.2],durations[:2]);self.assertEqual([1.]*5,durations[-5:])

    def test_heavier_vehicle_correction_preserves_alignment_reserve(self):
        c,p,_,contacts=self.setup_case()
        def solve(*args):return dict(first_delta_m_s=[20.-p.velocity[0],0.,0.])
        def advance(dt):
            if contacts[-1][1]!=0o37777:p.velocity[0]+=.04*dt
            p.seconds+=dt
        with patch('cm_approach_midcourse.transfer',side_effect=solve):
            result=execute(c,p,advance,lambda t:None,1800.)
        self.assertTrue(result['passed']);self.assertGreater(p.seconds,300.)
        self.assertGreaterEqual(1800.-p.seconds,900.)
        self.assertLess(abs(20.-p.velocity[0]),.05)
        self.assertEqual((0o31,0o37777),contacts[-1])

    def test_invalid_mode_releases_without_stepping(self):
        c,p,advance,contacts=self.setup_case('40')
        with self.assertRaises(ValueError):execute(c,p,advance,lambda t:None,1200.)
        self.assertEqual(0.,p.seconds);self.assertEqual([(0o31,0o37777)],contacts)
    def test_expired_correction_window_fails(self):
        c,p,advance,contacts=self.setup_case()
        with self.assertRaises(ValueError):execute(c,p,advance,lambda t:None,899.)
        self.assertEqual(0.,p.seconds)

if __name__=='__main__':unittest.main()
