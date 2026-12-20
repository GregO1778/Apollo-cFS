import copy,unittest
from test_cm_rendezvous_evidence import fixture as transfer
from cm_sps_braking_evidence import assess


def fixture():
    r=transfer();start=copy.deepcopy(r['plant'])
    start.update(mass_kg=10000.,rcs=dict(fuel_kg=100.,burned_kg=0.))
    start['sps']['burned_kg']=100.
    p=r['plant'];p.update(seconds=200.,mass_kg=9969.,rcs=dict(fuel_kg=99.,burned_kg=1.))
    p['sps'].update(fuel_kg=190.,oxidizer_kg=380.,burned_kg=130.)
    r['transitions'] += [dict(seconds=120.,engine_on=True),dict(seconds=130.,engine_on=False)]
    counts=[round(v/.03048) for v in (2.,-3.,-1.)]
    trim=dict(passed=True,error=None,start_seconds=140.,end_seconds=200.,final_relative_speed_m_s=.1,
        final_target=dict(position_m=[0,0,0],velocity_m_s=[0,0,0]),
        rows=[dict(channel31=0o37777,vehicle_velocity_m_s=[.04,0,0],target_velocity_m_s=[0,0,0],body_to_inertial=[1.,0,0,0]) for _ in range(5)])
    r['terminal_braking']=dict(mode='sps',passed=True,checks={'fixture':True},handoff_plant=start,start_seconds=100.,end_seconds=200.,rcs_trim=trim,
        attitude_verification=[dict(seconds=t,registers=['+00000']*3,body_to_inertial=[1.,0,0,0],stable_to_inertial=[1.,0,0,0],error_deg=0.,rate_deg_s=0.) for t in (105.,110.)],
        original_state_load=copy.deepcopy(r['midcourse']['csm_update']),ground_prediction=dict(position_m=[1.,0,0],velocity_m_s=[0,1.,0]),
        target_delta_inertial_m_s=[1.,2.,3.],target_delta_local_vertical_m_s=[2.,-3.,-1.],display_counts=counts,ignition_agc_seconds=120.,
        original_target_readback=dict(tig_agc_s=120.,delta_local_vertical_m_s=[v*.03048 for v in counts]),
        powered_samples=[dict(seconds=120.+i*.02,rate_rad_s=[.001,0.,0.]) for i in range(500)],peak_powered_rate_rad_s=.001,original_cutoff_state=dict(dsky=dict(program='40',noun='40',registers=['','+00000','+00123'])),historical_validation=False,complete_rendezvous=False)
    return r

class SpsEvidenceTests(unittest.TestCase):
    def test_continuous_mass_and_original_target_audit(self):
        a=assess(fixture());self.assertTrue(a['passed'],a);self.assertFalse(a['complete_rendezvous'])
    def test_changed_mass_target_and_handoff_rejected(self):
        for change in (lambda r:r['plant'].__setitem__('mass_kg',9999.),
            lambda r:r['terminal_braking']['original_target_readback'].__setitem__('tig_agc_s',121.),
            lambda r:r['terminal_braking']['handoff_plant']['position_m'].__setitem__(0,99),
            lambda r:r['terminal_braking']['attitude_verification'][-1]['body_to_inertial'].__setitem__(0,.9),
            lambda r:r['transitions'].pop()):
            r=fixture();change(r);self.assertFalse(assess(r)['passed'])
    def test_later_failure_does_not_relabel_successful_transfer(self):
        r=fixture();r['passed']=False;r['checks']['continuous_crew_braking']=False
        r['terminal_braking']['peak_powered_rate_rad_s']=.02
        a=assess(r);self.assertFalse(a['passed'])
        self.assertTrue(any('powered rate' in x for x in a['failures']))
        self.assertFalse(any('Prior transfer' in x for x in a['failures']))
        r['checks']['original_state_load']=False
        self.assertTrue(any('Prior transfer' in x for x in assess(r)['failures']))
    def test_unobserved_peak_and_missing_boundaries_rejected(self):
        for change in (lambda b:b['powered_samples'].pop(50),
                       lambda b:b['powered_samples'][50].update(rate_rad_s=[.03,0.,0.]),
                       lambda b:b['powered_samples'][50].update(rate_rad_s=[float('nan'),0.,0.]),
                       lambda b:b['powered_samples'].clear()):
            r=fixture();change(r['terminal_braking']);self.assertFalse(assess(r)['passed'])
    def test_incomplete_evidence_rejected(self):
        for r in ({},None,dict(passed=True)):self.assertFalse(assess(r)['passed'])

if __name__=='__main__':unittest.main()
