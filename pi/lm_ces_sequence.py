"""Estimated CES abort-stage sequencing around source-defined crew contacts.

LM handbook figure 2.1-19 describes DPS shutdown before delayed staging.
Delay and the physical shutdown guard are explicit engineering estimates;
this is not a complete CES relay, EPS-transfer or APS-pressurization model.
"""
import copy
import math

class LmCesSequence:
    def __init__(self, config):
        if not isinstance(config,dict) or set(config)-{'require_ags_engine_on','faults'}!={'powered','abort_delay_s','provenance'}:
            raise ValueError('Explicit CES power, abort delay and provenance required')
        if type(config['powered']) is not bool or type(config['abort_delay_s']) not in (int,float) or not math.isfinite(config['abort_delay_s']) or not 0<config['abort_delay_s']<=10:
            raise ValueError('CES power must be boolean and delay positive and bounded')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():
            raise ValueError('CES timing provenance required')
        if type(config.get('require_ags_engine_on',False)) is not bool:raise ValueError('Explicit AGS staging interlock selection required')
        faults=config.get('faults',{})
        if not isinstance(faults,dict) or set(faults)-{'delay_open','fire_open','delay_bypass'} or any(type(v) is not bool for v in faults.values()):raise ValueError('Explicit Boolean CES relay faults required')
        self.seconds=0.
        self.config=copy.deepcopy(config);self.abort_latched=False;self.deadline=None;self.fired=False;self.events=[]

    def update(self,seconds,channel30,descent_quiet,ags_engine_on=False):
        if type(channel30) is not int or not 0<=channel30<=0o77777 or type(descent_quiet) is not bool:
            raise ValueError('Current LM input contacts and physical shutdown state required')
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:
            raise ValueError('Finite CES boundary required')
        if type(ags_engine_on) is not bool:raise ValueError('Explicit AGS engine-on contact required')
        self.seconds=seconds
        if not self.config['powered']:return False
        authorized=not self.config.get('require_ags_engine_on',False) or not channel30&0o1000 or ags_engine_on
        # Luminary channel 30 bit 4: ABORT STAGE contact, active low.
        if not channel30 & 0o10 and self.deadline is None and not self.fired and authorized and (not self.abort_latched or getattr(self,'rearm_required',False)):
            self.abort_latched=True;self.deadline=None if self.config.get('faults',{}).get('delay_open',False) else seconds+(0 if self.config.get('faults',{}).get('delay_bypass',False) else self.config['abort_delay_s'])
            self.rearm_required=False
            self.events.append(dict(seconds=seconds,event='abort_stage_latched'))
        if self.abort_latched and not self.fired and self.deadline is not None and seconds+1e-12>=self.deadline and descent_quiet and not self.config.get('faults',{}).get('fire_open',False):
            self.fired=True;self.events.append(dict(seconds=seconds,event='ces_stage_fire'))
        return self.fired

    def set_power(self,powered,seconds):
        """Estimated non-retentive delay relay; completed pyrotechnics stay fired.

        Loss of power drops an unfinished timer; the DPS shutdown stays latched. A still-held
        crew contact must be qualified again and receive the full delay after
        recovery. This does not reconnect a released stage or restore DPS.
        """
        if type(powered) is not bool or type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:
            raise ValueError('Explicit CES power at monotone boundary required')
        self.seconds=seconds
        if powered==self.config['powered']:return
        self.config['powered']=powered
        if not powered and not self.fired:
            self.deadline=None;self.rearm_required=True
        self.events.append(dict(seconds=seconds,event='ces_power_restored' if powered else 'ces_power_lost'))

    def next_event(self,seconds):
        return self.deadline if self.deadline is not None and not self.fired and self.deadline>seconds+1e-12 else None

    def snapshot(self):
        return dict(abort_latched=self.abort_latched,deadline_s=self.deadline,fire_contact=self.fired,
                    events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),
                    complete_ces_model=False,flight_calibrated=False)
