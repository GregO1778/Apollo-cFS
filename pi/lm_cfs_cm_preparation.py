"""Prepare the original cFS CM, then let powered LM execution catch its clock.

No computer restart or clock assignment. CM waits at its initialized epoch while
LM/AGS/LVDC execute to that epoch; thereafter every command barrier is shared.
"""
from c1_cfs_powered import CfsLmComputer
from cm_cfs_lm_preparation import intervals
from original_cfs_client import TARGETS
from cfs_vehicle import check_barrier
from lm_cm_retained_handoff import prepare_cm

class PreparingCm(CfsLmComputer):
    def advance(self,seconds,ceil_boundary=False):
        if abs(seconds)<1e-10:return
        for _ in range(intervals(seconds)):
            self.bridge.command('CM','step',self.sequence+1,2);self.sequence+=1
            s=self.bridge.states['CM']
            if s['step_sequence']!=self.sequence or s['fault'] or not s['paused']:raise ValueError('CM preparation lost confirmed boundary')

class PreparedLm(CfsLmComputer):
    def __init__(self,bridge,cm_configuration=None,*,fast_cfs=False):
        if type(fast_cfs) is not bool:raise ValueError("Explicit cFS delivery mode required")
        super().__init__(bridge,'LM');self.prepared_cm=PreparingCm(bridge,'CM');self.cm_attached=False
        if fast_cfs:
            for computer in (self,self.prepared_cm):
                computer.bulk_wire_capture=True;computer.bulk_sensor_feedback=True;computer.parallel_barriers=True
        self.cm_last_frame=prepare_cm(self.prepared_cm) if cm_configuration is None else prepare_cm(self.prepared_cm,cm_configuration);self.preparation_sequence=self.prepared_cm.sequence
    def advance(self,seconds,ceil_boundary=False):
        for _ in range(intervals(seconds)):
            target=self.sequence+1
            if getattr(self,'parallel_barriers',False) and target>self.preparation_sequence:
                from cfs_barrier_batch import step_all
                step_all(self.bridge,target)
            else:
                for name in TARGETS:
                    if name=='CM' and target<=self.preparation_sequence:continue
                    self.bridge.command(name,'step',target,2)
            self.sequence=target
            if target>=self.preparation_sequence:
                self.prepared_cm.sequence=target;check_barrier(self.bridge.states,target)
            else:
                for name,s in self.bridge.states.items():
                    expected=self.preparation_sequence if name=='CM' else target
                    if s['step_sequence']!=expected or s['fault'] or not s['paused']:raise ValueError('CM/LM preparation catch-up lost confirmed boundary')
            if not self.cm_attached and target>self.preparation_sequence:
                rows=self.prepared_cm.command(dict(command='wire_drain'))['frames']
                if rows:self.cm_last_frame=rows[-1]
