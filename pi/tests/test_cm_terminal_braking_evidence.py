import copy,unittest
from test_cm_rendezvous_evidence import fixture as transfer
from cm_terminal_braking_evidence import assess


def fixture():
    r=transfer();p=r['plant'];p['rcs']=dict(fuel_kg=99.)
    start=dict(seconds=100.,position_m=p['position_m'][:],velocity_m_s=p['velocity_m_s'][:],fuel_kg=100.)
    p['seconds']=102.
    rows=[dict(seconds=100+i*.2,channel31=0o37777,vehicle_velocity_m_s=[.04,0,0],target_velocity_m_s=[0,0,0],body_to_inertial=[1,0,0,0]) for i in range(5)]
    r['terminal_braking']=dict(passed=True,error=None,start_state=start,start_seconds=100.,end_seconds=102.,
        final_target=dict(position_m=[0,0,0],velocity_m_s=[0,0,0]),final_relative_speed_m_s=.1,final_range_m=5.,fuel_used_kg=1.,rows=rows,
        original_guided_rendezvous=False,historical_validation=False,source_sha256='a'*64,checks=dict(source_unchanged=True))
    return r

class BrakingEvidenceTests(unittest.TestCase):
    def test_bounded_audit_passes_without_docking_claim(self):
        result=assess(fixture());self.assertTrue(result['passed'],result);self.assertFalse(result['complete_rendezvous'])
    def test_reset_geometry_fuel_and_contact_tampering_fail(self):
        for edit in (
            lambda r:r['terminal_braking']['start_state']['position_m'].__setitem__(0,99),
            lambda r:r['terminal_braking'].__setitem__('final_relative_speed_m_s',0),
            lambda r:r['terminal_braking'].__setitem__('fuel_used_kg',2),
            lambda r:r['terminal_braking']['rows'][0].__setitem__('channel31',0o37777&~0o100),
            lambda r:r['terminal_braking'].__setitem__('historical_validation',True)):
            r=fixture();edit(r);self.assertFalse(assess(r)['passed'])
    def test_attitude_preparation_requires_physical_orientation_agreement(self):
        r=fixture();b=r['terminal_braking']
        b['attitude_preparation']=dict(passed=True,start_seconds=100.,end_seconds=100.2,
            target_body_to_inertial=[1.,0,0,0],actual_body_to_inertial=[1.,0,0,0],source_sha256='b'*64,
            rows=[dict(error_deg=.1,rate_deg_s=.01) for _ in range(5)])
        for row in b['rows']:row['seconds']+=.2
        self.assertTrue(assess(r)['passed'],assess(r))
        b['attitude_preparation']['actual_body_to_inertial']=[0.,1.,0.,0.]
        self.assertFalse(assess(r)['passed'])

    def test_continuation_failure_preserves_prefix_result(self):
        r=fixture();r['passed']=False;r['checks']['continuous_crew_braking']=False
        a=assess(r);self.assertFalse(a['passed'])
        self.assertFalse(any('Prior transfer' in x for x in a['failures']))
        r['checks']['original_state_load']=False
        self.assertTrue(any('Prior transfer' in x for x in assess(r)['failures']))
    def test_forged_neutral_coast_rejected(self):
        from cm_terminal_braking_evidence import verify_contacts
        rows=fixture()['terminal_braking']['rows']
        for row in rows:row['phase']='settling'
        self.assertTrue(verify_contacts(rows))
        rows[0]['vehicle_velocity_m_s']=[.2,0,0]
        self.assertFalse(verify_contacts(rows))
        rows[0]['vehicle_velocity_m_s']=[.04,0,0];rows[2]['seconds']+=.02
        self.assertFalse(verify_contacts(rows))
    def test_incomplete_records_fail_closed(self):
        for r in ({},None,dict(passed=True)):self.assertFalse(assess(r)['passed'])

if __name__=='__main__':unittest.main()
