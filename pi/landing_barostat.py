"""Estimated first-order pressure port for the landing sequencer.

Threshold pressures use the existing NASA Glenn engineering atmosphere.
Response time, bias and deterministic faults are supplied estimates, not
measured Apollo barostat calibration or a complete electrical circuit model.
"""
import copy,math
from cm_entry_environment import pressure

class LandingBarostat:
    def __init__(self,config):
        fields={'initial_pressure_pa','time_constant_s','bias_pa','powered','stuck_pressure_pa','provenance'}
        if not isinstance(config,dict) or set(config)!=fields:raise ValueError('Complete pressure-port configuration required')
        for k in ('initial_pressure_pa','time_constant_s','bias_pa'):
            if type(config[k]) not in (int,float) or not math.isfinite(config[k]):raise ValueError('Finite barostat coefficients required')
        if config['initial_pressure_pa']<0 or config['time_constant_s']<=0 or type(config['powered']) is not bool:raise ValueError('Nonnegative pressure, positive lag and explicit power required')
        stuck=config['stuck_pressure_pa']
        if stuck is not None and (type(stuck) not in (int,float) or not math.isfinite(stuck) or stuck<0):raise ValueError('Nonnegative stuck pressure or null required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Barostat calibration provenance required')
        self.config=copy.deepcopy(config);self.seconds=None;self.pressure=config['initial_pressure_pa'];self.ambient=None
    def advance(self,seconds,ambient_pa):
        if any(type(v) not in (int,float) or not math.isfinite(v) or v<0 for v in (seconds,ambient_pa)):raise ValueError('Finite nonnegative pressure and clock required')
        if self.seconds is not None and seconds<self.seconds:raise ValueError('Monotone barostat clock required')
        dt=0 if self.seconds is None else seconds-self.seconds
        sensed=self.pressure+(ambient_pa-self.pressure)*(-math.expm1(-dt/self.config['time_constant_s']))
        self.seconds=seconds;self.pressure=sensed;self.ambient=ambient_pa
    def reached(self,altitude_m):
        if not self.config['powered']:return False
        sensed=self.pressure if self.config['stuck_pressure_pa'] is None else self.config['stuck_pressure_pa']
        return max(0.,sensed+self.config['bias_pa'])>=pressure(altitude_m,7000.)
    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config),seconds=self.seconds,ambient_pressure_pa=self.ambient,port_pressure_pa=self.pressure,flight_calibration_verified=False)


def estimated_configuration():
    return dict(initial_pressure_pa=0.,time_constant_s=.05,bias_pa=0.,powered=True,
        stuck_pressure_pa=None,provenance='Estimated 50 ms single-port lag with vacuum initialization, no bias or faults; not measured Apollo barostat calibration')
