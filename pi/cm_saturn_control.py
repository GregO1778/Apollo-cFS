"""CMC-to-Saturn source selection with explicit crew and IU interlocks.

IU031/051 are original enable/disable addresses. Rate demand subtracts from
measured body rate; powered-flight demand replaces attitude error only after
an explicit guidance-failure contact. LVDC guidance-return discretes remain
separate; this component does not synthesize an LVDC attitude reset.
"""
import copy,math
from cm_saturn_dac import CmSaturnDac,estimate as dac_estimate
from reference_frames import vector
COMMANDS={0o31:True,0o51:False}
class CmSaturnControl:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'dac','crew_cmc','guidance_failed','connected','provenance'}:raise ValueError('Complete CMC control link required')
        if any(type(c[k]) is not bool for k in ('crew_cmc','guidance_failed','connected')) or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit interlocks and provenance required')
        self.config=copy.deepcopy(c);self.receiver=CmSaturnDac(c['dac']);self.iu_enabled=False;self.seconds=0.;self.events=[];self.source='LVDC';self.delivered_din9=None
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone control boundary required')
        self.iu_enabled=COMMANDS[address];self.seconds=seconds;self.events.append(dict(address=address,seconds=seconds,iu_enabled=self.iu_enabled));return True
    def signals(self,errors,rates,coast):
        errors=vector(errors,3,'LVDC attitude errors');rates=vector(rates,3,'Physical rates')
        c=self.config;out=self.receiver.output(iu_enabled=self.iu_enabled,crew_cmc=c['crew_cmc'],guidance_failed=c['guidance_failed'],connected=c['connected'],coast=coast)
        self.source='CMC' if out['active'] else 'LVDC'
        if not out['active']:return errors,rates
        if coast:return [0.,0.,0.],[r-v for r,v in zip(rates,out['values'])]
        return out['values'],rates
    def drain_inputs(self,seconds):
        # D.KB15 = octal 000004000 in AS-512 source; assembled 26-bit
        # value is 0o2000. DIN9 is PIO057 bit 10, not interrupt line 9.
        level=int(self.source=='CMC')
        if level==self.delivered_din9:return []
        self.delivered_din9=level
        return [dict(command='input_bit',port=0o57,bit=10,level=level,seconds=seconds,source='CMC control DIN9')]
    def snapshot(self):return dict(configuration=copy.deepcopy(self.config),receiver=self.receiver.snapshot(),iu_enabled=self.iu_enabled,source=self.source,events=copy.deepcopy(self.events),saturn_control_connected=True,lvdc_guidance_return_discrete_available=True,delivered_din9=self.delivered_din9,flight_calibrated=False)
def estimate():return dict(dac=dac_estimate(),crew_cmc=False,guidance_failed=False,connected=True,provenance='Original IU031/051; explicit crew/failure/coast interlocks; estimated analog gains and direct source restoration; source selection delivered to LVDC PIO057 DIN9; no synthesized attitude reset')
