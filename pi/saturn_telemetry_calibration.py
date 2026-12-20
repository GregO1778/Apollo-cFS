"""Estimated stage telemetry calibration multiplexers and quantizers.

Original AS512 calibration selectors switch local measurement channels to
an explicit reference. Quantizer width/reference are engineering estimates.
This does not implement RF transmission or released-stage instrumentation.
"""
import copy,math
COMMANDS={('SIC',0o137):True,('SIC',0o177):False,('SII',0o3):True,('SII',0o23):False,('SIVB',0o112):True,('SIVB',0o7):False,('IU',0o42):True,('IU',0o22):False}
STAGES=('SIC','SII','SIVB','IU')
class TelemetryCalibration:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'bits','reference_fraction','stages','provenance'}:raise ValueError('Complete calibration configuration required')
        if type(c['bits']) is not int or not 1<=c['bits']<=24 or type(c['reference_fraction']) not in (int,float) or not math.isfinite(c['reference_fraction']) or not 0<=c['reference_fraction']<=1:raise ValueError('Bounded quantizer and calibration reference required')
        if not isinstance(c['stages'],dict) or set(c['stages'])!=set(STAGES):raise ValueError('Four instrument groups required')
        for q in c['stages'].values():
            if not isinstance(q,dict) or set(q)!={'powered','relay_fault'} or type(q['powered']) is not bool or q['relay_fault'] not in ('none','open','closed'):raise ValueError('Explicit power and calibration relay faults required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Calibration estimate provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.commands={s:False for s in STAGES};self.samples={s:{} for s in STAGES};self.connected={s:True for s in STAGES};self.words={s:{} for s in STAGES};self.events=[]
    def calibrating(self,stage):return self.config['stages'][stage]['relay_fault']=='closed' or self.commands[stage] and self.config['stages'][stage]['relay_fault']!='open'
    def _encode(self):
        top=(1<<self.config['bits'])-1
        for stage in STAGES:
            active=self.config['stages'][stage]['powered'] and self.connected[stage]
            self.words[stage]={k:round(min(1.,max(0.,self.config['reference_fraction'] if self.calibrating(stage) else v))*top) if active else None for k,v in self.samples[stage].items()}
    def command(self,stage,address,seconds):
        if (stage,address) not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact calibration selector boundary required')
        if self.config['stages'][stage]['powered']:self.commands[stage]=COMMANDS[stage,address]
        self._encode();self.events.append(dict(seconds=seconds,stage=stage,address=address,calibrating=self.calibrating(stage),words=copy.deepcopy(self.words[stage])));return True
    def advance(self,seconds,samples,connected):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone measurement epoch required')
        if not isinstance(samples,dict) or set(samples)!=set(STAGES) or not isinstance(connected,dict) or set(connected)!=set(STAGES) or any(type(v) is not bool for v in connected.values()):raise ValueError('Complete physical measurement groups required')
        for channels in samples.values():
            if not isinstance(channels,dict) or any(not isinstance(k,str) or not k or type(v) not in (int,float) or not math.isfinite(v) for k,v in channels.items()):raise ValueError('Finite named measurement channels required')
        self.seconds=seconds;self.samples=copy.deepcopy(samples);self.connected=dict(connected);self._encode()
    def snapshot(self,*,rf_transport_connected=False):return dict(seconds=self.seconds,commands=dict(self.commands),calibrating={s:self.calibrating(s) for s in STAGES},physical_samples=copy.deepcopy(self.samples),connected=dict(self.connected),words=copy.deepcopy(self.words),events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),rf_transport_connected=rf_transport_connected,flight_calibrated=False)
def estimate():return dict(bits=12,reference_fraction=.5,stages={s:dict(powered=True,relay_fault='none') for s in STAGES},provenance='AS512 local calibration-selector contacts; explicit estimated 12-bit quantizer and half-scale reference; normalized active-vehicle measurements, not flight telemetry channel calibration or RF transport')
