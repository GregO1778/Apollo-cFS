import copy
import json
import tempfile
import unittest
from pathlib import Path
from cm_water_sensitivity import assess, default_envelope, from_evidence, simulate
from cm_water_response import estimated_configuration

CONTACT = dict(state_is_preimpact=True, mass_kg=5300., downward_speed_m_s=9., seconds=3000.)

class SensitivityTests(unittest.TestCase):
    def test_complete_corner_coverage_and_preserved_input(self):
        before=copy.deepcopy(CONTACT)
        r=assess(CONTACT,duration=.1)
        self.assertTrue(r['passed']);self.assertEqual(16,len(r['cases']))
        self.assertEqual(16,len({tuple(c['configuration'][k] for k in sorted(default_envelope())) for c in r['cases']}))
        self.assertEqual(before,CONTACT);self.assertFalse(r['historical_validation'])
    def test_invalid_envelope_and_duration_rejected(self):
        for values in ([2,1],[0,1],[1,float('nan')],[1,1]):
            e=default_envelope();e['water_density_kg_m3']=values
            with self.assertRaises(ValueError):assess(CONTACT,e,duration=.01)
        for duration in (0,-1,float('inf'),121):
            with self.assertRaises(ValueError):simulate(CONTACT,estimated_configuration(),duration)
    def test_invalid_internal_steps_rejected_without_mutation(self):
        from cm_water_response import WaterResponse
        p=WaterResponse(CONTACT,estimated_configuration()); before=p.snapshot()
        for step in (0,-1,float('nan'),.001,True):
            with self.assertRaises(ValueError):p.advance(.02,integration_step=step)
            self.assertEqual(before,p.snapshot())

    def test_failed_buoyancy_corners_remain_failed(self):
        e=default_envelope();e['waterplane_area_m2']=[.01,.02]
        # Nominal convergence still succeeds but every inadequate corner fails.
        r=assess(CONTACT,e,duration=.02)
        self.assertFalse(r['passed']);self.assertEqual({},r['sampled_bounds'])
        self.assertTrue(all('error' in c for c in r['cases']))
    def test_evidence_flag_cannot_hide_different_contacts(self):
        native={'plant':{'earth_landing':{'impact':copy.deepcopy(CONTACT)}}}
        cfs=copy.deepcopy(native);cfs['plant']['earth_landing']['impact']['mass_kg']+=1
        r=dict(passed=True,runtime_unchanged=True,cm_entry_attitude=dict(native_cfs_match=True,native=native,cfs=cfs))
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'evidence.json';p.write_text(json.dumps(r),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'Contact records differ'):from_evidence(p,.02)

if __name__=='__main__':unittest.main()
