import unittest
from connected_stack_coast import endpoint,approach

class StackTests(unittest.TestCase):
    def setUp(self):
        self.run_data=dict(steps=1,control_and_routing_passed=True,passed=True,
                           final=dict(seconds=1,cm_control=dict(source='LVDC'),
                           propulsion=dict(stages={'SIVB':dict(attached=True)}),
                           mass_properties=dict(mass=65e3)))
        self.history=dict(barriers=1,output_counts_reconciled=True,
            computer_seconds={k:dict(numerator=1,denominator=1) for k in ('CM','LM','LVDC','AGS')})

    def test_missing_clock(self):
        del self.history['computer_seconds']['AGS']
        with self.assertRaisesRegex(ValueError,'Missing computer'):
            endpoint(self.run_data,{},self.history,{})

    def test_skew(self):
        self.history['computer_seconds']['LM']['numerator']=2
        with self.assertRaisesRegex(ValueError,'Epoch'):
            endpoint(self.run_data,{},self.history,{})

    def test_staging(self):
        self.run_data['final']['propulsion']['stages']['SIVB']['attached']=False
        with self.assertRaisesRegex(ValueError,'ownership'):
            endpoint(self.run_data,{},self.history,{})

    def test_trial(self):
        with self.assertRaisesRegex(ValueError,'Invalid trial'):
            approach(dict(configuration={}),{}, {},120,1,[0,0,0])
