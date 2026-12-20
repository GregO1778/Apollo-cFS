import unittest
from escape_pitch_motor import EscapePitchMotor, source_estimate
from audit_connected_staging import separation_history
from saturn_sequence_acceptance import STAGES


class PitchTiming(unittest.TestCase):
    def profile(self, rise):
        cfg = source_estimate(armed=True, lever_body_m=[7.,0.,0.], direction_body=[0.,0.,1.])
        return dict(cfg, duration_s=.6, rise_to_80_s=rise)

    def test_integrated_impulse_and_grain(self):
        for rise in (.06,.09,.12):
            for dt in (.02,.013,.001):
                c = self.profile(rise)
                m = EscapePitchMotor(c)
                spent = impulse = 0.
                for _ in range(round(.7/dt)):
                    fuel, force, torque = m.step(dt)
                    spent += fuel
                    impulse += force[2]*dt
                    self.assertAlmostEqual(torque[1], -7*force[2])
                self.assertAlmostEqual(spent,c['fuel_kg'])
                self.assertAlmostEqual(impulse,c['impulse_n_s'])
                self.assertEqual(m.step(.02)[0],0.)

    def test_rise_and_limits(self):
        for rise in (.06,.09,.12):
            m = EscapePitchMotor(self.profile(rise))
            def slope(t):
                return m.cumulative(t+.0001)-m.cumulative(t-.0001)
            self.assertAlmostEqual(slope(rise)/slope(.3), .8)
        for rise in (False, .059, .121, float('nan')):
            with self.assertRaises(ValueError):
                EscapePitchMotor(self.profile(rise))


class StageTiming(unittest.TestCase):
    def setUp(self):
        self.cfg={'propulsion':{'stages':{k:{'separation_delay_s':.03} for k in ('SIC','SII')}}}
        self.events=[dict(sequence=41,stage_mask=next(k for k,v in STAGES.items() if v=='SIC'),
                          address=0o157,cycle=2198615)]
        self.obs={'name':'SIC','seconds':180.38513671875}

    def test_dual_circuit_first_and_cut_boundary(self):
        events=self.events+[dict(self.events[0],sequence=42,address=0o122,cycle=2199838)]
        self.assertEqual(separation_history(events,self.cfg,[],180.36),[])
        self.assertEqual(separation_history(events,self.cfg,[self.obs],200)[0]['selector_sequence'],41)

    def test_missing_extra_and_stale(self):
        for rows in ([],[self.obs,self.obs],[dict(self.obs,seconds=181.)]):
            with self.assertRaises(ValueError):
                separation_history(self.events,self.cfg,rows,200)

class ModelIdentity(unittest.TestCase):
    def test_drift_rejected_before_replay(self):
        from unittest.mock import patch
        import transient_audit as audit
        folder = audit.BASE.parents[2]/'r13-20261213'
        with patch.object(audit,'sources',return_value={}), patch.object(audit,'stream') as stream:
            with self.assertRaisesRegex(ValueError,'Model identity'):
                audit.check(folder,'early')
            stream.assert_not_called()

class RawGroups(unittest.TestCase):
    def test_pseudo_outputs_and_invalid_termination(self):
        from cfs_mission_capture import agc_groups
        class Source:
            states={'CM':dict(cycles=64)}
            def command(self,target,action):
                self.called=(target,action)
                return dict(paused=1,fault=0,cycles=64,state=self.groups.pop(0))
        bridge=Source()
        rows=[[700,65535,i,i] for i in range(1,9)]
        bridge.groups=[dict(wire_batch=rows,wire_batch_empty=False),
                       dict(wire_batch=[],wire_batch_empty=True)]
        frames=agc_groups(bridge,'CM')
        self.assertEqual(bridge.called,('CM','wire_batch'))
        self.assertEqual(frames[-1],dict(address=700,value=65535,cycle=8,sequence=8))
        for bad,empty in [(rows,True),(rows[:7],False),(rows[:1]*2,True),
                          ([[2,3,65,1]],True),([[2,1<<32,1,1]],True)]:
            bridge.groups=[dict(wire_batch=bad,wire_batch_empty=empty)]
            with self.assertRaises(ValueError):agc_groups(bridge,'CM')
