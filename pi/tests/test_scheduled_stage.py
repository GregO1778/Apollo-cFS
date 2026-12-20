import unittest
from original_fleet import OriginalFleet
from test_stage_acquisition import STAGE


class ScheduledStageTests(unittest.TestCase):
    def setUp(self):
        self.f=OriginalFleet();self.f.command({'command':'load'})
        self.f.command({'command':'connect_vehicle','configuration':{'attached_stage':STAGE}})
    def tearDown(self):self.f.close()
    def test_barrier_delivery_and_one_impulse(self):
        self.f.command({'command':'schedule_stage','at':.5})
        s=self.f.command({'command':'step','seconds':.48})
        self.assertEqual(s['vehicle']['attached_mass_kg'],1500)
        s=self.f.command({'command':'step','seconds':.02})
        self.assertEqual(s['vehicle']['attached_mass_kg'],0)
        self.assertEqual(s['vehicle']['released_body']['integration_steps'],0)
        self.assertEqual(s['events'][-1]['actual_computer_seconds'],.5)
        self.assertEqual(s['vehicle']['stage_events'][0]['command_source'],'scenario schedule')
        s=self.f.command({'command':'step','seconds':.5})
        self.assertEqual(s['vehicle']['released_body']['integration_steps'],25)
        self.assertEqual(s['vehicle']['pipa_pulses'][0],6)
        self.assertEqual(s['computers']['Artemis072']['sensors']['pipa'],[0,0,0])
    def test_validation_cancellation_and_manual_conflict(self):
        for at in (-1,.001,float('nan')):
            with self.assertRaises(ValueError):self.f.command({'command':'schedule_stage','at':at})
        s=self.f.command({'command':'schedule_stage','at':.5})
        with self.assertRaises(ValueError):self.f.command({'command':'schedule_stage','at':1})
        with self.assertRaises(ValueError):self.f.command({'command':'separate_stage'})
        self.f.command({'command':'cancel','id':s['pending'][0]['id']})
        self.f.command({'command':'separate_stage'})
        with self.assertRaises(ValueError):self.f.command({'command':'schedule_stage','at':1})


if __name__=='__main__':unittest.main()
