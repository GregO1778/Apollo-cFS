"""Estimated powered CM annunciator load for existing Saturn connector outputs.

No historical CM connector pinout is implied. Redundant contacts OR into
named indications through independent open-wire faults; each lamp is an
estimated resistive load. Umbilical loss drops indications, never invents an
abort command or writes an AGC input. This is a display consumer, not EDS.
"""
import copy, math
NAMES=tuple(['sii_engine_'+str(i+1) for i in range(5)]+['sivb_engine','aft_interstage','ullage','lv_rate'])
WIRES=tuple(['sii_'+b+'_'+str(i+1) for b in ('a','b') for i in range(5)]+['sivb_a','sivb_b','aft_a','aft_b','ullage_commanded','rate_a','rate_b'])
class CmSaturnPanel:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'voltage_v','minimum_v','lamp_resistance_ohm','failed_open','connected','provenance'}:raise ValueError('Complete panel supply, loads and connection required')
        for k in ('voltage_v','minimum_v','lamp_resistance_ohm'):
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<(0 if k=='voltage_v' else 1e-9):raise ValueError('Finite physical panel electrical values required')
        if type(c['connected']) is not bool or not isinstance(c['failed_open'],list) or len(set(c['failed_open']))!=len(c['failed_open']) or not set(c['failed_open'])<=set(WIRES):raise ValueError('Explicit panel connection and unique open wires required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Panel estimate provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.energy_j=0.;self.power_w=0.;self.lamps={n:False for n in NAMES};self.transitions=[]
    def advance(self,seconds,outputs,rate_lights):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone panel boundary required')
        required={'sii_a','sii_b','sivb_a','sivb_b','aft_a','aft_b','ullage_commanded','ullage_thrust_present'}
        if not isinstance(outputs,dict) or set(outputs)!=required or not isinstance(rate_lights,dict) or set(rate_lights)!={'A','B'}:raise ValueError('Complete physical connector outputs required')
        for b in ('a','b'):
            if not isinstance(outputs['sii_'+b],list) or len(outputs['sii_'+b])!=5 or any(type(x) is not bool for x in outputs['sii_'+b]):raise ValueError('Five engine contacts per bank required')
        if any(type(outputs[k]) is not bool for k in required-{'sii_a','sii_b'}) or any(type(v) is not bool for v in rate_lights.values()):raise ValueError('Boolean physical indication contacts required')
        c=self.config;active=c['connected'] and c['voltage_v']>=c['minimum_v']
        def wire(name,value):return active and name not in c['failed_open'] and value
        lamps={'sii_engine_'+str(i+1):any(wire('sii_'+b+'_'+str(i+1),outputs['sii_'+b][i]) for b in ('a','b')) for i in range(5)}
        lamps.update(sivb_engine=any(wire('sivb_'+b,outputs['sivb_'+b]) for b in ('a','b')),aft_interstage=any(wire('aft_'+b,outputs['aft_'+b]) for b in ('a','b')),ullage=wire('ullage_commanded',outputs['ullage_commanded']),lv_rate=any(wire('rate_'+b.lower(),v) for b,v in rate_lights.items()))
        # Contacts sampled at this boundary are held over the next interval.
        self.energy_j+=(seconds-self.seconds)*self.power_w
        self.seconds=seconds;self.power_w=sum(lamps.values())*c['voltage_v']**2/c['lamp_resistance_ohm']
        if lamps!=self.lamps:self.transitions.append(dict(seconds=seconds,lamps=dict(lamps),power_w=self.power_w))
        self.lamps=lamps
    def snapshot(self):return dict(seconds=self.seconds,lamps=dict(self.lamps),power_w=self.power_w,energy_j=self.energy_j,transitions=copy.deepcopy(self.transitions),configuration=copy.deepcopy(self.config),flight_calibrated=False,agc_input_wiring=False)
def estimate():return dict(voltage_v=28.,minimum_v=18.,lamp_resistance_ohm=280.,failed_open=[],connected=True,provenance='Documented engineering estimate: named Saturn connector outputs, redundant OR contacts, 28 V supply and 280 ohm lamps, 18 V visible threshold; not recovered CM panel pinout or lamp calibration')
