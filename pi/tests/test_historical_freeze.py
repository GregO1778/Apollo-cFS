import copy
import json
import math
import unittest
from historical_freeze import PACKAGE,verify


class ReferenceFreeze(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data=json.loads(PACKAGE.read_bytes())

    def test_replay(self):
        self.assertTrue(verify(self.data,list(self.data['inputs'])))
        self.assertIsNone(self.data['historical_agreement_passed'])
        self.assertEqual(len(self.data['required']),27)

    def test_rotated_bound(self):
        x=self.data['required']['iu/161.2']
        self.assertAlmostEqual(x['position_budget']['limit_norm'],1000+math.sqrt(3)*70.5)
        self.assertAlmostEqual(x['velocity_budget']['limit_norm'],5+math.sqrt(3)*.45)
        self.assertIn('iu/350',self.data['excluded'])

    def test_independence(self):
        for ids in [['event/splashdown'],['state/loi_cutoff'],['iu/161.2'],
                    ['state/entry_interface'],['unknown'],['launch-geometry']*2]:
            with self.subTest(ids=ids),self.assertRaises(ValueError):
                verify(self.data,ids)

    def test_mutations(self):
        for path,value in [
          (('clock','comparison_apply_onboard_update'),True),
          (('required','iu/712.65','frame'),'PACSS10'),
          (('required','iu/161.2','range_seconds'),161),
          (('required','state/tei_cutoff','measurement_uncertainty'),0),
          (('required','event/splashdown','limit_s'),60),
          (('required','state/loi_cutoff','speed_m_s'),0),
          (('inputs','abort/static','report'),'Apollo 17 abort'),
          (('sources',next(iter(self.data['sources']))),'0'*64),
          (('historical_agreement_passed',),True)]:
            item=copy.deepcopy(self.data)
            node=item
            for key in path[:-1]:
                node=node[key]
            node[path[-1]]=value
            with self.subTest(path=path),self.assertRaises(ValueError):
                verify(item,[])
