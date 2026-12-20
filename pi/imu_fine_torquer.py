"""Ideal stable-member fine torquing from pulse-timed VirtualAGC output.

Axes are the moving stable-member axes, not Euler gimbal axes. The torquer
quantum must be supplied with its provenance; no flight calibration is inferred.
"""
import math
from reference_frames import advance, quaternion, vector


class ImuFineTorquer:
    def __init__(self, config):
        if not isinstance(config, dict) or set(config)-{'response'} != {'radians_per_pulse', 'provenance'}:
            raise ValueError('Fine torquer requires three pulse scales and provenance')
        self.quantum = vector(config['radians_per_pulse'], 3, 'Fine torquer pulse scale')
        if any(not 0 < q < 1e-4 for q in self.quantum):
            raise ValueError('Positive fine torquer scale below 100 microradians required')
        if not isinstance(config['provenance'], str) or not config['provenance'].strip():
            raise ValueError('Fine torquer provenance required')
        self.provenance = config['provenance']
        self.pulses = [0, 0, 0]
        self.absolute_pulses = [0, 0, 0]
        self.response = None
        if 'response' in config:
            r = config['response']
            if not isinstance(r,dict) or set(r)!={'lag_s','maximum_rate_rad_s','provenance'}:
                raise ValueError('Fine torquer response requires lag, rate and provenance')
            if any(type(r[k]) not in (int,float) or not math.isfinite(r[k]) or r[k]<=0 for k in ('lag_s','maximum_rate_rad_s')):
                raise ValueError('Positive finite fine torquer response parameters required')
            if not isinstance(r['provenance'],str) or not r['provenance'].strip():
                raise ValueError('Fine torquer response provenance required')
            self.response=dict(r)
        self.pending = [0.,0.,0.]
        self.powered = True
        self.rejected_pulses = [0,0,0]
        self.discarded_angle = [0.,0.,0.]
        self.failed_axes = set()

    def set_hardware(self, *, powered=None, failed_axes=None):
        """Estimated pulse-demand loss on supply interruption; no replay on return."""
        if self.response is None:raise ValueError('Explicit response model required for hardware faults')
        if powered is not None and type(powered) is not bool:raise ValueError('Boolean torquer power required')
        if failed_axes is not None and (not isinstance(failed_axes,(list,tuple)) or any(type(i) is not int or i not in (0,1,2) for i in failed_axes) or len(set(failed_axes))!=len(failed_axes)):
            raise ValueError('Distinct failed torquer axes 0..2 required')
        next_power=self.powered if powered is None else powered
        next_failed=self.failed_axes if failed_axes is None else set(failed_axes)
        for i in range(3):
            if not next_power or i in next_failed:
                self.discarded_angle[i]+=self.pending[i];self.pending[i]=0.
        self.powered=next_power;self.failed_axes=next_failed

    def step(self, stable, dt):
        """Analytic isotropic first-order response with a vector rate limit.

        These are explicitly supplied engineering parameters, not measured gyro
        dynamics. One common lag keeps a constant demand direction between edges.
        """
        stable=quaternion(stable)
        if type(dt) not in (int,float) or not math.isfinite(dt) or dt<=0:
            raise ValueError('Positive finite fine torquer interval required')
        if self.response is None or not self.powered:return stable
        magnitude=math.hypot(*self.pending)
        if not magnitude:return stable
        rate=self.response['maximum_rate_rad_s'];tau=self.response['lag_s']
        saturated=min(dt,max(0.,(magnitude-rate*tau)/rate))
        remaining=(magnitude-rate*saturated)*math.exp(-(dt-saturated)/tau)
        fraction=max(0.,min(1.,1.-remaining/magnitude))
        motion=[x*fraction for x in self.pending]
        result=advance(stable,motion,1.)
        self.pending=[x-y for x,y in zip(self.pending,motion)]
        return result

    @staticmethod
    def decode(word):
        if type(word) is not int or not 0 <= word <= 0o77777:
            raise ValueError('Fine gyro word must be a 15-bit integer')
        count = word & 0o3777
        if count == 0:
            return None
        if count != 1:
            raise ValueError('Pulse-timed gyro adapter required; batched output cannot drive physical coupling')
        axis = ((word & 0o30000) >> 12) - 1
        if not word & 0o4000 or axis < 0:
            raise ValueError('Fine gyro pulse requires power and a selected axis')
        return axis, -1 if word & 0o40000 else 1

    def apply(self, stable, word):
        stable = quaternion(stable)
        decoded = self.decode(word)
        if decoded is None:
            return stable
        axis, sign = decoded
        if self.response is not None:
            if not self.powered or axis in self.failed_axes:
                self.rejected_pulses[axis]+=1
                return stable
            self.pending[axis]+=sign*self.quantum[axis]
            self.pulses[axis]+=sign;self.absolute_pulses[axis]+=1
            return stable
        angle = [0., 0., 0.]
        angle[axis] = sign * self.quantum[axis]
        result = advance(stable, angle, 1.)
        self.pulses[axis] += sign
        self.absolute_pulses[axis] += 1
        return result

    def snapshot(self):
        result = dict(signed_pulses_xyz=self.pulses[:], absolute_pulses_xyz=self.absolute_pulses[:],
                    radians_per_pulse=self.quantum[:], provenance=self.provenance,
                    analog_servo_modeled=self.response is not None, physical_calibration_validated=False)
        if self.response is not None:
            result.update(response=dict(self.response),pending_angle_rad=self.pending[:],powered=self.powered,failed_axes=sorted(self.failed_axes),rejected_pulses=self.rejected_pulses[:],discarded_angle_rad=self.discarded_angle[:])
        return result
