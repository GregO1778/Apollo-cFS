"""Prepare an independent cFS LM before the CM catches its epoch.

Only original crew inputs and CPU steps are used. No memory/state restoration.
The initialized LM waits while other CPUs catch up; then all share barriers.
"""
import math
from c1_cfs_powered import CfsLmComputer
from original_cfs_client import TARGETS
from cfs_vehicle import check_barrier
from cm_active_lm_handoff import prepare_lm


def intervals(seconds):
    if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 0<seconds<=10:
        raise ValueError('Positive bounded preparation interval required')
    steps=round(seconds/.02)
    if steps<1 or abs(steps*.02-seconds)>1e-8:raise ValueError('Preparation requires 20 ms intervals')
    return steps


class PreparingLm(CfsLmComputer):
    def command(self,c):
        if c.get("command")=="input_bit":
            self.cpu_input_bit(c["channel"],c["bit"],c["level"]);return self.status()
        return super().command(c)

    def advance(self,seconds,ceil_boundary=False):
        if abs(seconds)<1e-10:return
        for _ in range(intervals(seconds)):
            self.bridge.command('LM','step',self.sequence+1,2)
            self.sequence+=1
            packet=self.bridge.states['LM']
            if packet['step_sequence']!=self.sequence or packet['fault'] or not packet['paused']:
                raise ValueError('LM preparation lost confirmed boundary')


class PreparedCm(CfsLmComputer):
    def __init__(self,bridge):
        super().__init__(bridge,'CM')
        self.prepared_lm=PreparingLm(bridge)
        self.lm_attached=False
        _,self.lm_last_frame=prepare_lm(self.prepared_lm)
        self.preparation_sequence=self.prepared_lm.sequence

    def advance(self,seconds,ceil_boundary=False):
        for _ in range(intervals(seconds)):
            target=self.sequence+1
            for name in TARGETS:
                if name=='LM' and target<=self.preparation_sequence:continue
                self.bridge.command(name,'step',target,2)
            self.sequence=target
            if target>=self.preparation_sequence:
                self.prepared_lm.sequence=target
                check_barrier(self.bridge.states,target)
            else:
                for name,packet in self.bridge.states.items():
                    expected=self.preparation_sequence if name=='LM' else target
                    if packet['step_sequence']!=expected or packet['fault'] or not packet['paused']:
                        raise ValueError('Preparation catch-up lost confirmed boundary')
            if not self.lm_attached and target>self.preparation_sequence:
                rows=self.prepared_lm.command(dict(command='wire_drain'))['frames']
                if rows:self.lm_last_frame=rows[-1]
