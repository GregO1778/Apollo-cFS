import unittest
from agc_state_units import encode,decode,state_words

class StateUnitsTests(unittest.TestCase):
    def test_exact_reference_values_and_sign(self):
        self.assertEqual(encode(.5,1),[0o20000,0])
        self.assertEqual(encode(-.5,1),[0o57777,0o77777])
        self.assertEqual(state_words([1,-1,0],[0,0,0],1)['words'],[0,2,0o77777,0o77775,0,0,0,0,0,0,0,0,0,100])
        self.assertEqual(decode([0o77777,0o77777],1),0)
    def test_rounding_and_sphere_scaling(self):
        for sphere in ('moon','earth'):
            values=[1747400.12,-8.3,27.8,1600.001,-18.21,3.98,123.456]
            r=state_words(values[:3],values[3:6],values[6],sphere)
            for actual,wanted,step in zip(r['decoded_values'],values,r['quantization_steps']):
                self.assertLessEqual(abs(actual-wanted),step/2+1e-9)
        self.assertEqual(state_words([1,0,0],[0,0,0],0,'earth')['quantization_steps'][0],2)
    def test_reject_invalid_or_unrepresentable_values(self):
        for v in (True,float('nan'),float('inf'),1,-1):
            with self.assertRaises(ValueError):encode(v,1)
        with self.assertRaises(ValueError):state_words([0,0],[0,0,0],0)
        with self.assertRaises(ValueError):decode([0,0o40000],1)

if __name__=='__main__':unittest.main()
