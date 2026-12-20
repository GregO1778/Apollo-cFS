"""AS-512 IU FCC switch-point commands with caller-supplied control banks.

GFP_DATA_PACK labels IU 175/101/121/141/002 (octal) switch points 1/2/3/4/6.
Optional banks 4/6 require explicit caller coefficients; absent banks remain unmodeled.
No flight gains, relay transient, power voting or stage identity is inferred.
"""
import copy
from saturn_fcc import scalar

SWITCH_POINTS={0o175:1,0o101:2,0o121:3,0o141:4,0o2:6}
STAGES={0o2000000,0o4000000,0o10000000,0o40000000}
IU=0o40000000


class FccSelectors:
    def __init__(self,fcc,banks,hardware=None):
        if not isinstance(banks,dict) or not {1,2,3}<=set(banks) or bool(set(banks)-{1,2,3,4,6}) or any(type(k) is not int for k in banks):
            raise ValueError('Explicit banks for all three FCC switch points required')
        if any(not isinstance(v,str) or v not in fcc.banks for v in banks.values()):
            raise ValueError('Every switch point must name a configured FCC bank')
        if hardware is not None:
            if not isinstance(hardware,dict) or set(hardware)!={'powered','failed_coils','stuck_point','provenance'} or type(hardware['powered']) is not bool or not isinstance(hardware['failed_coils'],list) or any(type(x) is not int or x not in banks for x in hardware['failed_coils']) or len(set(hardware['failed_coils']))!=len(hardware['failed_coils']) or hardware['stuck_point'] is not None and (type(hardware['stuck_point']) is not int or hardware['stuck_point'] not in banks) or not isinstance(hardware['provenance'],str) or not hardware['provenance'].strip():raise ValueError('Explicit selector relay power, coils, jam and provenance required')
        self.hardware=copy.deepcopy(hardware);self.rejected=[]
        self.fcc=fcc;self.banks=dict(banks);self.sequence=0;self.cycle=-1
        self.events=[];self.unmodeled={};self.fault=None
        if self.hardware is not None and self.hardware['stuck_point'] is not None:self.fcc.select(self.banks[self.hardware['stuck_point']])

    def consume(self,event,seconds):
        if self.fault:raise ValueError('FCC selector fault: '+self.fault)
        try:
            seconds=scalar(seconds,'selector time')
            if not isinstance(event,dict) or any(type(event.get(k)) is not int for k in ('sequence','cycle','stage_mask','address')):
                raise ValueError('Integer selector fields required')
            if event['sequence']!=self.sequence+1 or event['cycle']<=self.cycle:
                raise ValueError('Missing, duplicate or reversed selector event')
            if event['stage_mask'] not in STAGES or not 0<=event['address']<=127:
                raise ValueError('Invalid selector stage/address')
            if abs(event['cycle']*168/2048000-seconds)>1e-8 or abs(self.fcc.seconds-seconds)>1e-8:
                raise ValueError('FCC must advance to the exact selector cycle')
            point=SWITCH_POINTS.get(event['address']) if event['stage_mask']==IU else None
            if point is not None and point in self.banks:
                h=self.hardware
                if h is None or h['powered'] and point not in h['failed_coils'] and h['stuck_point'] is None:self.fcc.select(self.banks[point])
                else:self.rejected.append(dict(sequence=event['sequence'],cycle=event['cycle'],requested_point=point,reason='stuck' if h['stuck_point'] is not None else 'unpowered' if not h['powered'] else 'failed coil'))
                self.events.append(dict(sequence=event['sequence'],cycle=event['cycle'],seconds=seconds,
                                        switch_point=point,bank=self.banks[point]))
                if h is not None:self.events[-1].update(actual_bank=self.fcc.bank,coil_accepted=bool(h['powered'] and point not in h['failed_coils'] and h['stuck_point'] is None))
            else:
                point=None
                key=f"{event['stage_mask']:o}/{event['address']:03o}"
                self.unmodeled[key]=self.unmodeled.get(key,0)+1
            self.sequence=event['sequence'];self.cycle=event['cycle']
            return point
        except ValueError as error:
            self.fault=str(error);raise

    def snapshot(self):
        result=dict(sequence=self.sequence,cycle=self.cycle,events=copy.deepcopy(self.events),
                    banks=dict(self.banks),unmodeled=dict(self.unmodeled),fault=self.fault,
                    physical_relays_verified=False,as512_coefficients_verified=False)
        if self.hardware is not None:result.update(hardware=copy.deepcopy(self.hardware),rejected=copy.deepcopy(self.rejected),actual_bank=self.fcc.bank)
        return result
