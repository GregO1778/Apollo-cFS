"""CMC error-DAC receiver for the Saturn guidance connector.

Artemis P11/NEEDLER uses channel 12 error-counter enable (bit 6),
coarse alignment (bit 4), and Saturn takeover (bit 9). yaAGC emits signed
magnitude bursts on 174-176. Analog conversion is explicitly configured.
This receiver does not yet switch the Saturn FCC or LVDC discrete inputs.
"""
import copy
import math

class CmSaturnDac:
    def __init__(self,config):
        if not isinstance(config,dict) or set(config)!={'powered','limit_counts','rate_rad_s_per_count','attitude_rad_per_count','provenance'}:
            raise ValueError('Complete CMC Saturn DAC definition required')
        if type(config['powered']) is not bool or type(config['limit_counts']) is not int or not 1<=config['limit_counts']<=16383:
            raise ValueError('Explicit DAC power and bounded count envelope required')
        for key in ('rate_rad_s_per_count','attitude_rad_per_count'):
            if type(config[key]) not in (int,float) or not math.isfinite(config[key]) or config[key]==0:raise ValueError('Finite nonzero DAC conversion required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('DAC conversion provenance required')
        self.config=copy.deepcopy(config);self.powered=config['powered'];self.channel12=0;self.counts=[0,0,0];self.sequence=0;self.cycle=-1;self.fault=None

    def set_power(self,powered):
        if self.fault:raise ValueError(self.fault)
        if type(powered) is not bool:raise ValueError('Boolean DAC power required')
        self.powered=powered
        if not powered:self.counts=[0,0,0]

    def consume(self,frame):
        if self.fault:raise ValueError(self.fault)
        try:
            if not isinstance(frame,dict) or any(type(frame.get(k)) is not int for k in ('sequence','cycle','address','value')):raise ValueError('Complete integer CMC wire frame required')
            if frame['sequence']!=self.sequence+1 or frame['cycle']<self.cycle:raise ValueError('Missing or reversed CMC wire frame')
            a,v=frame['address'],frame['value'];counts=self.counts[:];channel=self.channel12
            if a in (0o12,0o174,0o175,0o176) and not 0<=v<=0o77777:raise ValueError('15-bit DAC interface word required')
            if a==0o12:
                channel=v
                if not v&0o40:counts=[0,0,0]
            elif a in (0o174,0o175,0o176):
                magnitude=v&0o37777
                if magnitude>192:raise ValueError('DAC burst exceeds original adapter envelope')
                if self.powered and channel&0o70==0o40:
                    axis=a-0o174;counts[axis]+=(-magnitude if v&0o40000 else magnitude)
                    if abs(counts[axis])>self.config['limit_counts']:raise ValueError('DAC accumulation exceeds configured physical envelope')
            self.channel12=channel;self.counts=counts;self.sequence=frame['sequence'];self.cycle=frame['cycle']
        except ValueError as error:self.fault=str(error);raise

    def output(self,*,iu_enabled,crew_cmc,coast,guidance_failed,connected):
        if self.fault:raise ValueError(self.fault)
        if any(type(v) is not bool for v in (iu_enabled,crew_cmc,coast,guidance_failed,connected)):raise ValueError('Explicit guidance interlock contacts required')
        active=self.powered and connected and iu_enabled and crew_cmc and bool(self.channel12&0o400) and self.channel12&0o70==0o40 and (coast or guidance_failed)
        scale=self.config['rate_rad_s_per_count'] if coast else self.config['attitude_rad_per_count']
        return dict(active=active,mode='rate' if coast else 'attitude_error',values=[v*scale if active else 0. for v in self.counts])

    def snapshot(self):return dict(sequence=self.sequence,cycle=self.cycle,powered=self.powered,channel12=self.channel12,counts=self.counts[:],fault=self.fault,configuration=copy.deepcopy(self.config),saturn_control_connected=False,flight_calibrated=False)

def estimate():
    return dict(powered=True,limit_counts=384,rate_rad_s_per_count=-math.radians(.5)/64,attitude_rad_per_count=-math.radians(16.875)/384,provenance='Original Artemis channel bits and signed-burst transport; synthetic P27 SATRATE +/-256 probe produces 64 signed counts; estimated analog gains, not flight calibration')
