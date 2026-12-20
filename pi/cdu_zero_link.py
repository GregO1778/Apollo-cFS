"""Functional common-zero delivery; pulse-train and gimbal reacquisition unmodeled."""


class CduZeroLink:
    def __init__(self):
        self.assertions = 0
        self.last_source_cycle = 0
        self.last_delivery_seconds = None

    def deliver(self, state, seconds, reset_axis):
        count, cycle = state.get('cdu_zero_assertions'), state.get('cdu_zero_cycle')
        if type(count) is not int or type(cycle) is not int or count < self.assertions or cycle < self.last_source_cycle:
            raise ValueError('Missing or regressed CDU zero telemetry; rebuild the AGC engine')
        if count-self.assertions > 64: raise ValueError('Too many unconsumed CDU zero assertions')
        for _ in range(count-self.assertions):
            for axis in range(3): reset_axis(axis)
        if count != self.assertions:
            self.last_source_cycle = cycle
            self.last_delivery_seconds = float(seconds)
        self.assertions = count

    def snapshot(self):
        return {'assertions_delivered':self.assertions,'last_source_cycle':self.last_source_cycle,
                'last_delivery_seconds':self.last_delivery_seconds,
                'pulse_train_modeled':False,'continuous_angle_transfer':False}
