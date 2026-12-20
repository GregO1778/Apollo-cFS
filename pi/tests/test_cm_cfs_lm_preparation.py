import unittest,math
from validate_original_cfs import RATES
from unittest.mock import patch
from cm_cfs_lm_preparation import PreparedCm,PreparingLm,intervals
from cm_active_lm_handoff import AdvanceProxy

class Bridge:
    def __init__(self):
        self.states={n:dict(computer=n,cycles=0,scheduler_ticks=0,state=dict(cycles=0),paused=1,fault=0,step_sequence=0) for n in ('CM','LM','AGS','LVDC')}
        self.calls=[]
    def command(self,name,action,address=0,value=0):
        self.calls.append((name,action,address,value))
        if action=='step':
            self.states[name]['step_sequence']=address
            self.states[name]['cycles']=math.ceil(RATES[name]*address/50)
            self.states[name]['state']['cycles']=self.states[name]['cycles']
        return dict(wire_available=False)

class PreparationTests(unittest.TestCase):
    def test_catchup_never_resteps_prepared_lm(self):
        b=Bridge()
        def prepare(lm):
            lm.advance(.06);lm.wire_capture_enabled=True
            return .06,dict(sequence=0,cycle=-1)
        with patch('cm_cfs_lm_preparation.prepare_lm',prepare):c=PreparedCm(b)
        b.calls.clear();c.advance(.10)
        self.assertEqual([x[2] for x in b.calls if x[:2]==('LM','step')],[4,5])
        self.assertEqual(c.prepared_lm.sequence,5)
        self.assertTrue(all(s['step_sequence']==5 for s in b.states.values()))
    def test_fault_stops_catchup(self):
        b=Bridge()
        with patch('cm_cfs_lm_preparation.prepare_lm',lambda lm:(0,dict(sequence=0,cycle=-1))):c=PreparedCm(b)
        b.states['LM']['fault']=1
        with self.assertRaises(ValueError):c.advance(.02)
    def test_proxy_sequence_is_live(self):
        class C:sequence=2
        c=C();proxy=AdvanceProxy(c,lambda s:None);c.sequence=3
        self.assertEqual(proxy.sequence,3)
    def test_nonboundary_steps_rejected(self):
        for value in (.01,0,float('nan'),11):
            with self.assertRaises(ValueError):intervals(value)
    def test_input_contact_uses_bit_operation(self):
        b=Bridge();lm=PreparingLm(b)
        with patch.object(lm,'status',return_value={}):lm.command(dict(command='input_bit',channel=26,bit=3,level=1))
        self.assertEqual(b.calls[-1],('LM','input_bit',26|(3<<9),1))

class ComparisonTests(unittest.TestCase):
    def reports(self):
        from copy import deepcopy
        from run_cm_rendezvous_cfs_acceptance import CPU_FIELDS
        state={k:0 for k in CPU_FIELDS}
        records={k:{} for k in ('departure','midcourse','arrival_braking','target_handoff','hard_dock_settling')}
        records['lm_initialization']=dict(state=deepcopy(state))
        records['active_lm']=dict(state=deepcopy(state),link=dict(boundaries=2,fault=None,phase='ready',output_sha256={'CM':'a','LM':'b'},cm_cycles=3,lm_cycles=3,backend='native',ags_feedback_connected=False))
        a=dict(continuation={k:0 for k in ('passed','checks','start','end','target','joint','rows','error','historical_validation')})
        a['continuation'].update(active_lm=True,records=records)
        b=deepcopy(a);b['continuation']['records']['active_lm']['link'].update(backend='cfs',ags_feedback_connected=True)
        return a,b
    def test_backend_metadata_is_not_physics(self):
        from run_cm_continuous_approach_cfs_acceptance import compare_runs
        a,b=self.reports()
        with patch('run_cm_continuous_approach_cfs_acceptance.compare_prefix',return_value={}):
            self.assertTrue(all(compare_runs(a,b).values()))
    def test_changed_physics_output_and_cpu_rejected(self):
        from run_cm_continuous_approach_cfs_acceptance import compare_runs
        for mutate in (lambda r:r.update(end=1),lambda r:r['records']['active_lm']['link']['output_sha256'].update(LM='changed'),lambda r:r['records']['active_lm']['state'].update(pc=1),lambda r:r.update(active_lm=False)):
            a,b=self.reports();mutate(b['continuation'])
            with patch('run_cm_continuous_approach_cfs_acceptance.compare_prefix',return_value={}):
                self.assertFalse(all(compare_runs(a,b).values()))
