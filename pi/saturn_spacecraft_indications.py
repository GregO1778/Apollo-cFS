"""Estimated redundant IU-to-spacecraft indication circuits.

AS512 GFP_DATA_PACK defines enable/reset contacts. Chamber thresholds,
open-wire behavior and indication voting are engineering estimates. This
models the powered connector outputs, not CM panel lamps or a CM input map.
"""
import copy,math
COMMANDS={0o174:(('sii_a','aft_a'),True),0o54:(('sii_b','aft_b'),True),0o23:(('sivb_a',),True),0o163:(('sivb_b',),True),0o63:(('sivb_a',),False),0o41:(('sivb_b',),False),0o176:(('ullage',),True),0o102:(('ullage',),False)}
NAMES={'sii_a','sii_b','aft_a','aft_b','sivb_a','sivb_b','ullage'}
class SpacecraftIndications:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'powered','failed_open','chamber_threshold','provenance'}:raise ValueError('Complete spacecraft indication definition required')
        if type(c['powered']) is not bool or not isinstance(c['failed_open'],list) or len(set(c['failed_open']))!=len(c['failed_open']) or not set(c['failed_open'])<=NAMES:raise ValueError('Explicit supply and unique circuit faults required')
        v=c['chamber_threshold']
        if type(v) not in (int,float) or not math.isfinite(v) or not 0<v<1 or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Finite threshold and provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.enabled={k:False for k in sorted(NAMES)};self.events=[];self.transitions=[]
        self.inputs=dict(sii_fractions=[0.]*5,sivb_fraction=0.,sii_attached=True,sivb_attached=True,aft_released=False,ullage_force_n=0.)
        self.outputs=self._outputs()
    def actual(self,name):return self.config['powered'] and self.enabled[name] and name not in self.config['failed_open']
    def _outputs(self):
        q=self.inputs;t=self.config['chamber_threshold'];out={}
        for channel in ('sii_a','sii_b'):out[channel]=[bool(self.actual(channel) and q['sii_attached'] and v<t) for v in q['sii_fractions']]
        for channel in ('sivb_a','sivb_b'):out[channel]=bool(self.actual(channel) and q['sivb_attached'] and q['sivb_fraction']<t)
        for channel in ('aft_a','aft_b'):out[channel]=bool(self.actual(channel) and q['sii_attached'] and q['aft_released'])
        out['ullage_commanded']=bool(self.actual('ullage') and q['sivb_attached'])
        out['ullage_thrust_present']=bool(out['ullage_commanded'] and q['ullage_force_n']>0)
        return out
    def _capture(self):
        out=self._outputs()
        if out!=self.outputs:self.transitions.append(dict(seconds=self.seconds,outputs=copy.deepcopy(out)))
        self.outputs=out
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact connector selector epoch required')
        channels,level=COMMANDS[address]
        if self.config['powered']:
            for name in channels:self.enabled[name]=level
        self.events.append(dict(seconds=seconds,address=address,powered=self.config['powered']));self._capture();return True
    def advance(self,seconds,*,sii_fractions,sivb_fraction,sii_attached,sivb_attached,aft_released,ullage_force_n):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone connector boundary required')
        if not isinstance(sii_fractions,list) or len(sii_fractions)!=5 or any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=1 for v in sii_fractions+[sivb_fraction]):raise ValueError('Physical chamber fractions required')
        if any(type(v) is not bool for v in (sii_attached,sivb_attached,aft_released)) or type(ullage_force_n) not in (int,float) or not math.isfinite(ullage_force_n) or ullage_force_n<0:raise ValueError('Physical attachment and ullage feedback required')
        self.seconds=seconds;self.inputs=dict(sii_fractions=sii_fractions[:],sivb_fraction=sivb_fraction,sii_attached=sii_attached,sivb_attached=sivb_attached,aft_released=aft_released,ullage_force_n=ullage_force_n);self._capture()
    def snapshot(self,*,cm_panel_connected=False):return dict(seconds=self.seconds,enabled=copy.deepcopy(self.enabled),outputs=copy.deepcopy(self.outputs),physical_inputs=copy.deepcopy(self.inputs),events=copy.deepcopy(self.events),transitions=copy.deepcopy(self.transitions),configuration=copy.deepcopy(self.config),cm_panel_connected=cm_panel_connected,flight_calibrated=False)
def estimate():return dict(powered=True,failed_open=[],chamber_threshold=.65,provenance='AS512 IU selector enables/resets; SA507 nominal J-2 65 percent thrust-OK proxy; pressure-to-thrust mapping, failed-open and stage-disconnection policies are documented engineering estimates; CM panel wiring remains separate')
