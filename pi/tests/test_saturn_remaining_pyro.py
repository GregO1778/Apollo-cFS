import copy,itertools,unittest
from saturn_propulsion import SaturnPropulsion
from saturn_propulsion_acceptance import advance_to
from test_saturn_separation_power import configuration,command
from test_saturn_tower import TowerTests
from saturn_tower_configuration import configure
from saturn_flight import SaturnFlight

class RemainingPyroTests(unittest.TestCase):
    def aft(self,states):
        c=configuration();c['aft_interstage_power']=copy.deepcopy(c['stages']['SIC']['separation_power'])
        for i,(powered,failed) in enumerate(zip(states[::2],states[1::2]),1):c['aft_interstage_power']['circuits'][str(i)].update(powered=powered,failed=failed)
        p=SaturnPropulsion(c);command(p,0o143);command(p,0o157);advance_to(p,.04)
        # Keep source cycle monotonic with physical elapsed time.
        p.cycle=int(p.seconds*2048000/168)
        command(p,0o163,0o4000000);command(p,0o42,0o4000000)
        return p
    def test_aft_redundancy_and_mass(self):
        for states in itertools.product((False,True),repeat=4):
            p=self.aft(states);advance_to(p,.1)
            self.assertEqual(p.interstage_released,(states[0] and not states[1]) or (states[2] and not states[3]))
            self.assertAlmostEqual(p.mass+p.released_mass,p.initial_mass)
    def test_aft_power_recovery(self):
        p=self.aft((False,False,False,False));advance_to(p,.1);self.assertFalse(p.interstage_released)
        p.set_aft_interstage_power(2,True);advance_to(p,.14);self.assertTrue(p.interstage_released)
        with self.assertRaises(ValueError):p.set_aft_interstage_power(1,True)
    def tower(self):
        c,n=TowerTests().configuration();c,_,_=configure(c,n);c.pop('pad');c['tower']['automatic_crew_after_aft_release_s']=None
        c['tower']['firing_power']=configuration()['stages']['SIC']['separation_power']
        c['tower']['firing_power']['circuits']['1']['failed']=True
        p=SaturnFlight(c)
        for name in ('SIC','SII'):p.propulsion.stages[name]['attached']=False
        p.propulsion.interstage_released=True;p.propulsion.initial_mass=p.propulsion.mass;p._recenter(p._properties(p._masses()))
        return p
    def test_tower_failed_primary_backup_and_disconnect(self):
        p=self.tower();p.command_tower_jettison(1)
        for i in range(5):p.advance((i+1)*.02)
        self.assertFalse(p.tower['released']);p.command_tower_jettison(2)
        for i in range(5,8):p.advance((i+1)*.02)
        self.assertTrue(p.tower['released']);self.assertEqual(len(p.bodies),1)
        with self.assertRaises(ValueError):p.set_tower_power(1,True)
    def test_tower_held_contact_power_recovery(self):
        p=self.tower();p.set_tower_power(2,False);p.command_tower_jettison(2);p.advance(.02)
        self.assertFalse(p.tower['released']);p.set_tower_power(2,True)
        for i in range(1,4):p.advance((i+1)*.02)
        self.assertTrue(p.tower['released'])

if __name__=='__main__':unittest.main()
