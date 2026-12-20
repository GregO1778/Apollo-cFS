"""Bounded, estimated IMU coarse-align servo; source-derived pulse interface.

Artemis and Luminary IMU_MODE_SWITCHING_ROUTINES shift desired-minus-measured CDU angles
right by two: each command pulse represents four 15-bit CDU angle counts.
yaAGC BurstOutput emits sign-magnitude bursts, NOT ones-complement words.
The lag and maximum gimbal rate must be supplied as engineering parameters.
"""
import math
from reference_frames import gimbal_angles, multiply, inverse, quaternion


class ImuCoarseServo:
    quantum = 4 * 2 * math.pi / 32768

    def __init__(self, config, *, middle_limit_rad=math.pi/3):
        if not isinstance(config, dict) or set(config) != {'rate_rad_s', 'lag_s', 'provenance'}:
            raise ValueError('Coarse servo requires rate, lag and provenance')
        for name in ('rate_rad_s', 'lag_s'):
            value = config[name]
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError('Positive finite coarse servo '+name+' required')
        if not isinstance(config['provenance'], str) or not config['provenance'].strip():
            raise ValueError('Coarse servo provenance required')
        self.config = dict(config)
        if type(middle_limit_rad) not in (int,float) or not math.isfinite(middle_limit_rad) or not 0<middle_limit_rad<math.pi/2:
            raise ValueError('Coarse servo envelope must stay below the coordinate singularity')
        self.middle_limit_rad = middle_limit_rad
        self.error = [0., 0., 0.]
        self.commanded = [0, 0, 0]
        self.moved = [0., 0., 0.]
        self.channel12 = 0
        self.powered = True
        self.failed_axes = set()
        self.hardware_observed = False
        self.discarded = [0., 0., 0.]
        self.rejected = [0, 0, 0]

    def set_hardware(self, *, powered=None, failed_axes=None):
        """Explicit engineering outage model: clear demand, require fresh enable."""
        if powered is not None and type(powered) is not bool:
            raise ValueError('Boolean coarse servo power required')
        if failed_axes is not None and (not isinstance(failed_axes,(list,tuple)) or any(type(i) is not int or i not in (0,1,2) for i in failed_axes) or len(set(failed_axes))!=len(failed_axes)):
            raise ValueError('Distinct failed coarse servo axes required')
        power=self.powered if powered is None else powered
        failed=self.failed_axes if failed_axes is None else set(failed_axes)
        for i in range(3):
            if not power or i in failed:
                self.discarded[i]+=self.error[i]
                self.error[i]=0.
        if not power:self.channel12=0
        self.powered=power;self.failed_axes=failed;self.hardware_observed=True

    def consume(self, address, value):
        if type(value) is not int or not 0 <= value <= 0o77777:
            raise ValueError('15-bit coarse servo word required')
        if address == 0o12:
            if not self.powered:return
            self.channel12 = value
            # CDU error-counter disable clears accumulated electrical demand.
            if not value & 0o40:
                self.error = [0., 0., 0.]
        elif address in (0o174, 0o175, 0o176):
            count = value & 0o37777
            if count > 192:
                raise ValueError('Coarse burst exceeds archived adapter envelope')
            axis = address - 0o174
            if not self.powered or axis in self.failed_axes:
                self.rejected[axis] += count
                return
            if self.channel12 & 0o50 == 0o50 and not self.channel12 & 0o20:
                signed = -count if value & 0o40000 else count
                self.commanded[axis] += signed
                self.error[axis] += signed * self.quantum

    def step(self, dt, imu_to_inertial, stable):
        if type(dt) not in (int, float) or not math.isfinite(dt) or dt <= 0:
            raise ValueError('Positive coarse servo interval required')
        if not self.powered or self.channel12 & 0o70 != 0o50 or not any(self.error):
            return quaternion(stable)
        angles = gimbal_angles(imu_to_inertial, stable, middle_limit_rad=self.middle_limit_rad)
        movements = []
        for error in self.error:
            # Analytic saturated first-order response: no boundary-size overshoot.
            limit = self.config['rate_rad_s']; tau = self.config['lag_s']
            magnitude = abs(error); threshold = limit*tau
            saturated = min(dt, max(0., (magnitude-threshold)/limit))
            remaining = (magnitude-limit*saturated)*math.exp(-(dt-saturated)/tau)
            movements.append(math.copysign(magnitude-remaining, error))
        angles = [a+b for a,b in zip(angles, movements)]
        if abs(angles[2]) > self.middle_limit_rad:
            raise ValueError('Coarse servo reaches configured gimbal envelope')
        def axis_q(axis, angle):
            q = [math.cos(angle/2), 0., 0., 0.]
            q[axis+1] = math.sin(angle/2)
            return q
        # body-to-stable = Ry(inner) Rz(middle) Rx(outer).
        relative = multiply(multiply(axis_q(1, angles[1]), axis_q(2, angles[2])), axis_q(0, angles[0]))
        result = quaternion(multiply(imu_to_inertial, inverse(relative)))
        self.error = [a-b for a,b in zip(self.error, movements)]
        self.moved = [a+b for a,b in zip(self.moved, movements)]
        return result

    def snapshot(self):
        result = dict(configuration=dict(self.config), command_pulses=self.commanded[:],
                    residual_error_rad=self.error[:], moved_rad=self.moved[:],
                    flight_calibration_verified=False)
        if self.hardware_observed:
            result.update(powered=self.powered,failed_axes=sorted(self.failed_axes),
                          discarded_demand_rad=self.discarded[:],rejected_pulses=self.rejected[:],
                          outage_model='Engineering estimate: demand loss and fresh coarse enable required')
        return result
