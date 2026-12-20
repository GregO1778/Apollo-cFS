"""Sampled frequency-centroid tracker; explicit parameters, not a PLL circuit."""
import copy
import math

class FrequencyTracker:
    def __init__(self, config):
        keys={"time_constant_s","maximum_slew_hz_s","capture_error_hz",
              "acquisition_seconds","loss_seconds","minimum_return_weight"}
        if not isinstance(config,dict) or set(config)!=keys:
            raise ValueError("Complete frequency tracker configuration required")
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in config.values()):
            raise ValueError("Finite frequency tracker parameters required")
        if any(config[k]<=0 for k in ("time_constant_s","maximum_slew_hz_s","capture_error_hz")):
            raise ValueError("Positive tracker response parameters required")
        if any(not 0<=config[k]<=600 for k in ("acquisition_seconds","loss_seconds")):
            raise ValueError("Tracker dwell outside supported range")
        if config["minimum_return_weight"]<=0:
            raise ValueError("Positive return threshold required")
        self.config=copy.deepcopy(config)
        self.last_time=None
        self.frequency=None
        self.since=None
        self.lost_since=None
        self.locked=False
        self.good=False

    def update(self, seconds, frequency_hz, return_weight):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or (
                self.last_time is not None and seconds<self.last_time):
            raise ValueError("Frequency tracker time must be finite and monotonic")
        if type(return_weight) not in (int,float) or not math.isfinite(return_weight) or return_weight<0:
            raise ValueError("Finite nonnegative return weight required")
        if frequency_hz is not None and (type(frequency_hz) not in (int,float) or not math.isfinite(frequency_hz)):
            raise ValueError("Finite Doppler frequency required")
        dt=0 if self.last_time is None else seconds-self.last_time
        if dt>60:raise ValueError("Frequency tracker updates must be at most 60 seconds apart")
        c=self.config
        signal=frequency_hz is not None and return_weight>=c["minimum_return_weight"]
        if signal:
            # Ideal initial frequency pull-in; no simulated sweep oscillator.
            if self.frequency is None:self.frequency=frequency_hz
            else:
                correction=(frequency_hz-self.frequency)*(-math.expm1(-dt/c["time_constant_s"]))
                bound=c["maximum_slew_hz_s"]*dt
                self.frequency+=max(-bound,min(bound,correction))
        eligible=signal and abs(frequency_hz-self.frequency)<=c["capture_error_hz"]
        if eligible:
            self.lost_since=None
            if self.since is None:self.since=seconds
            self.locked=self.locked or seconds-self.since+1e-12>=c["acquisition_seconds"]
        else:
            self.since=None
            if self.lost_since is None:self.lost_since=seconds
            if seconds-self.lost_since+1e-12>=c["loss_seconds"]:self.locked=False
        self.good=bool(eligible and self.locked)
        self.last_time=seconds
        return self.snapshot()

    def snapshot(self):
        return dict(frequency_hz=self.frequency,locked=self.locked,data_good=self.good,
                    eligible_since_seconds=self.since,lost_since_seconds=self.lost_since,
                    sample_seconds=self.last_time,configuration=copy.deepcopy(self.config),
                    flight_calibration_verified=False,
                    model="sampled first-order centroid tracker with slew limit and ideal initial pull-in")
