import copy,math,unittest
from test_cm_sps_braking_evidence import fixture as braking_fixture
from kepler_reference import propagate
from run_cm_continuous_approach_cfs_acceptance import compare_runs
from cm_continuous_approach_evidence import assess

def fixture(active=False):
    r=braking_fixture();radius=6678166.;mu=3.986032e14;velocity=math.sqrt(mu/radius)
    initial=dict(position_m=[radius,0.,0.],velocity_m_s=[0.,velocity,0.])
    r['intercept']['target']=initial
    for item in (r['intercept'],):
        item['vehicle_position_m']=[radius+3.,4.,0.];item['vehicle_velocity_m_s']=[.1,velocity,0.]
    b=r['terminal_braking'];b['handoff_plant'].update(position_m=[radius+3.,4.,0.],velocity_m_s=[.1,velocity,0.])
    r['plant']['velocity_m_s']=[.1,velocity,0.];b['rcs_trim']['final_target']['velocity_m_s']=[0.,velocity,0.]
    start=copy.deepcopy(r['plant']);start['configuration']=dict(mu_m3_s2=mu,radius_m=6378166.,gravity={'j2':0.})
    end=copy.deepcopy(start);end.update(seconds=510.,position_m=[5.,0.,0.],velocity_m_s=[0.,0.,0.])
    ref=propagate(initial['position_m'],initial['velocity_m_s'],200.,mu)
    handoff=dict(seconds=300.,reference=ref,physical=dict(seconds=300.,**ref),cm={'seconds':300.})
    records=dict(target_handoff=handoff,midcourse=dict(passed=True,end={'seconds':280.},rows=[dict(delta_m_s=[0.,0.,0.],channel31=0o37777)]*5),
                 hard_dock_settling=dict(start_seconds=500.,end_seconds=510.,channel31=0o37777))
    for name,begin in (('departure',250.),('arrival_braking',350.)):
        maneuver=copy.deepcopy(b);maneuver['start_seconds']=begin-10
        maneuver['powered_samples']=[dict(seconds=begin+i*.02,rate_rad_s=[.001,0.,0.]) for i in range(500)]
        records[name]=maneuver
        r['transitions'] += [dict(seconds=begin,engine_on=True),dict(seconds=begin+10,engine_on=False)]
    target=dict(seconds=510.,position_m=[10.,0.,0.],velocity_m_s=[0.,0.,0.],rcs=dict(burned_kg=0.,fuel_kg=100.),fault=None)
    joint=dict(phase='hard_docked',ring_latches=[True]*12,fault=None,last={'internal_moment_residual_nm':[0.,0.,0.]},events=[
        dict(name='probe_capture',seconds=490.,contact_checks={k:True for k in ('closing','transverse','angular_rate','lateral','axis_alignment','clocking','front_approach')}),dict(name='crew_retract',seconds=491.),dict(name='twelve_ring_latches_engaged',seconds=499.)])
    if active:
        r['state']={'cycles':510};target.update(engine_on=False,configuration={'central_body':'earth'},gravity={'mu_m3_s2':mu},body_to_inertial=[1.,0.,0.,0.],stable_to_inertial=[1.,0.,0.,0.])
        target['rcs']['burned_kg']=.1
        records['active_lm']=dict(state=dict(cycles=510,pgns_initialization={'reference_matrix_valid':1},dsky={'program':'00'},sensors={'cdu':[0,0,0]}),
            link=dict(fault=None,phase='ready',cm_cycles=510,lm_cycles=510,boundaries=10500,output_sha256={'CM':'a'*64,'LM':'b'*64}))
    r['continuation']=dict(passed=True,checks={'fixture':True},start=start,end=end,target=target,joint=joint,records=records,rows=[{'seconds':490.},{'seconds':499.}],active_lm=active,historical_validation=False)
    r['plant']=end
    return r

class ContinuousApproachEvidenceTests(unittest.TestCase):
    def test_active_and_passive_contact_evidence(self):
        for active in (False,True):
            result=assess(fixture(active));self.assertTrue(result['passed'],result)
    def test_rejects_state_clock_capture_reserve_and_settling_tampering(self):
        for change in (
            lambda a:a['records']['target_handoff']['physical']['position_m'].__setitem__(0,0.),
            lambda a:a['records']['active_lm']['link'].__setitem__('lm_cycles',511),
            lambda a:a['joint']['ring_latches'].__setitem__(0,False),
            lambda a:a['joint']['events'][0]['contact_checks'].__setitem__('closing',False),
            lambda a:a['end']['rcs'].__setitem__('fuel_kg',49.),
            lambda a:a['records']['hard_dock_settling'].__setitem__('end_seconds',501.),
            lambda a:a['records']['departure']['powered_samples'].pop(20),
            lambda a:a['joint'].__setitem__('ring_latches',[]),
            lambda a:a['joint']['events'][0].__setitem__('contact_checks',{}),
            lambda a:a['end'].__setitem__('mass_kg',9000.),
            lambda a:a['records']['departure']['powered_samples'][20].__setitem__('rate_rad_s',[float('nan'),0.,0.]),
            lambda a:a['records']['arrival_braking']['original_target_readback'].__setitem__('tig_agc_s',0.),
            lambda a:a.__setitem__('historical_validation',True)):
            r=fixture(True);change(r['continuation']);self.assertFalse(assess(r)['passed'])
    def test_invalid_reference_radius_fails_closed(self):
        r=fixture();r['intercept']['target']['position_m']=[0.,0.,0.]
        self.assertFalse(assess(r)['passed'])

    def test_missing_or_failed_evidence_does_not_pass(self):
        for value in ({},None,dict(passed=True),dict(passed=False,continuation={})):
            self.assertFalse(assess(value)['passed'])
    def test_runtime_comparison_includes_complete_continuation(self):
        native=dict(continuation=dict(passed=True,target=dict(position_m=[1,2,3]),joint=dict(phase='hard_docked')))
        actual=copy.deepcopy(native)
        self.assertTrue(compare_runs(native,actual)['continuous_approach'])
        actual['continuation']['target']['position_m'][0]+=1
        self.assertFalse(compare_runs(native,actual)['continuous_approach'])
        self.assertFalse(compare_runs(native,{})['continuous_approach'])

if __name__=='__main__':unittest.main()
