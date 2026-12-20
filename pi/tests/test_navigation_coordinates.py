import copy
import json
from pathlib import Path
import unittest
from navigation_coordinates import epoch_seconds,transform_state,convert_uniform_epoch
from navigation_initialization import compile_inputs,run_native


def epoch(day=2440000,seconds='0'):
    return dict(day=day,seconds=seconds,scale='TAI')


def fixture():
    return dict(position_m=[2,0,0],velocity_m_s=[3,0,0],epoch=epoch(seconds='1.25'),
        clock_zero=epoch(),sphere='moon',transform=dict(source_frame='synthetic rotating test frame',
        rotation_to_agc=[[0,-1,0],[1,0,0],[0,0,1]],angular_velocity_agc_rad_s=[0,0,2],
        origin_position_agc_m=[10,20,30],origin_velocity_agc_m_s=[1,2,3],
        epoch=epoch(seconds='1.25'),provenance='Analytical unit fixture, not an astronomical ephemeris'))


class NavigationCoordinatesTests(unittest.TestCase):
    def test_rotation_origin_and_transport_velocity(self):
        r=transform_state(fixture())
        self.assertEqual(r['position_m'],[10,22,30])
        self.assertEqual(r['velocity_m_s'],[-3,5,3])
        self.assertEqual(r['epoch_seconds'],1.25)

    def test_uniform_epoch_day_rollover_and_fraction(self):
        self.assertEqual(epoch_seconds(epoch(2440001,'0.000001'),epoch(2440000,'86399.999999')),0.000002)
        self.assertEqual(epoch_seconds(epoch(seconds='0'),epoch(seconds='1.25')),-1.25)

    def test_explicit_uniform_time_conversion_rollovers(self):
        before=epoch(2441659,'86390.123456789')
        tt=convert_uniform_epoch(before,'TT')
        self.assertEqual(tt,dict(day=2441660,seconds='22.307456789',scale='TT'))
        self.assertEqual(convert_uniform_epoch(tt,'TAI'),before)
        self.assertEqual(convert_uniform_epoch(epoch(2441660,'0'),'TT')['seconds'],'32.184')
        with self.assertRaises(ValueError):convert_uniform_epoch(epoch(0,'0') | {'scale':'TT'},'TAI')
        with self.assertRaises(ValueError):convert_uniform_epoch(before,'UTC')

    def test_same_instant_requires_explicit_normalization(self):
        tai=epoch(seconds='10.000001')
        tt=convert_uniform_epoch(tai,'TT')
        with self.assertRaises(ValueError):epoch_seconds(tt,tai)
        self.assertEqual(epoch_seconds(convert_uniform_epoch(tt,'TAI'),tai),0)
        c=fixture()
        c['epoch']=convert_uniform_epoch(c['epoch'],'TT')
        c['clock_zero']=convert_uniform_epoch(c['clock_zero'],'TT')
        c['transform']['epoch']=convert_uniform_epoch(c['transform']['epoch'],'TT')
        self.assertEqual(transform_state(c),transform_state(fixture()))

    def test_reject_unknown_or_inconsistent_transform(self):
        for change in (lambda c:c['epoch'].update(scale='UTC'),
                       lambda c:c['clock_zero'].update(scale='TT'),
                       lambda c:c['transform'].update(epoch=epoch()),
                       lambda c:c['transform'].update(provenance=''),
                       lambda c:c['transform'].update(rotation_to_agc=[[-1,0,0],[0,1,0],[0,0,1]]),
                       lambda c:c['transform'].update(angular_velocity_agc_rad_s=[0,float('nan'),0])):
            c=fixture();change(c)
            with self.assertRaises(ValueError):transform_state(c)

    def test_transformed_states_through_both_original_agcs(self):
        root=Path(__file__).resolve().parents[1]
        c=json.loads((root/'scenarios/dual-agc-initialization.json').read_text())
        c['reference_frame']='explicit_transforms'
        for computer in c['computers'].values():
            for vehicle in computer['states']:computer['states'][vehicle]=fixture()
        bundle=compile_inputs(c)
        r=run_native(bundle)
        self.assertTrue(r['passed'],r.get('error'))
        for computer in ('LM','CM'):
            for state in bundle['encodings'][computer]['states'].values():
                for actual,wanted,step in zip(state['decoded_values'],[10,22,30,-3,5,3,1.25],state['quantization_steps']):
                    self.assertLessEqual(abs(actual-wanted),step/2+1e-10)


if __name__=='__main__':unittest.main()
