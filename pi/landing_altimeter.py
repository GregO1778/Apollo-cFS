"""Nominal LR FM range/Doppler converter, not a calibrated RF circuit.

LMA790-3-LM, LM10 and subsequent, pp.2.2-35--38:
9.58 GHz; +/-4 or +/-20 MHz over a 7 ms ramp; mean of raw D1/D2 frequencies times 15/16;
RDG requires the range tracker and TL1/TL2; scale transition at 2500 ft.
The equivalent signed beat convention is range frequency plus closing Doppler.
Flyback, RF phase/noise, thermal drift and circuit tolerances are not modeled.
"""
import copy
import math
from radar_frequency_tracker import FrequencyTracker

C = 299792458.0
CARRIER_HZ = 9.58e9
RAMP_SECONDS = .007
TRANSITION_M = 2500 * .3048

class LandingAltimeter:
    def __init__(self, config):
        if not isinstance(config, dict) or set(config) != {"tracker", "initial_low_scale", "provenance"}:
            raise ValueError("Complete FM altimeter configuration required")
        if type(config["initial_low_scale"]) is not bool:
            raise ValueError("Explicit initial altimeter scale required")
        if not isinstance(config["provenance"], str) or not config["provenance"].strip():
            raise ValueError("Altimeter parameter provenance required")
        self.config = copy.deepcopy(config)
        self.tracker = FrequencyTracker(config["tracker"])
        self.low_scale = config["initial_low_scale"]
        self.last = None

    def update(self, seconds, distance, closing_speed, weight, doppler):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds < 0 or (
                self.last is not None and not 0 <= seconds-self.last["seconds"] <= 60):
            raise ValueError("Altimeter time must be finite, monotonic and at most 60 seconds apart")
        if distance is not None and (type(distance) not in (int, float) or not math.isfinite(distance) or distance < 0):
            raise ValueError("Finite nonnegative altimeter range required")
        if closing_speed is not None and (type(closing_speed) not in (int, float) or not math.isfinite(closing_speed)):
            raise ValueError("Finite altimeter radial speed required")
        if (distance is None) != (closing_speed is None):
            raise ValueError("Altimeter range and radial speed must be supplied together")
        if not isinstance(doppler, list) or len(doppler) != 3:
            raise ValueError("Three Doppler tracker states required")
        for state in doppler:
            if not isinstance(state, dict) or type(state.get("data_good")) is not bool:
                raise ValueError("Doppler tracker validity required")
            frequency = state.get("frequency_hz")
            if frequency is not None and (type(frequency) not in (int,float) or not math.isfinite(frequency)):
                raise ValueError("Finite Doppler tracker frequency required")
            if state["data_good"] and frequency is None:
                raise ValueError("Valid Doppler tracker requires a frequency")
        # Scale is the transmitter setting for this sample, not a decision made
        # using the true geometry. Only a valid measured range changes it.
        used_low_scale = self.low_scale
        slope = (40e6 if used_low_scale else 8e6) / RAMP_SECONDS
        range_factor = 2 * slope / C
        true_doppler = None if distance is None else 2*CARRIER_HZ*closing_speed/C
        beat = None if distance is None else distance*range_factor + true_doppler
        candidate = copy.deepcopy(self.tracker)
        tracked = candidate.update(seconds, beat, weight)
        compensation_good = all(s["data_good"] for s in doppler[:2])
        # The inputs are raw mixer frequencies in Hz. Handbook p.2.2-21
        # explicitly averages D1/D2 before the 15/16 conversion. The later
        # p.2.2-38 sum refers to converter products, not two raw frequencies.
        compensation = (15/32)*(doppler[0]["frequency_hz"] + doppler[1]["frequency_hz"]) if compensation_good else None
        recovered = (tracked["frequency_hz"]-compensation)/range_factor if tracked["data_good"] and compensation_good else None
        good = recovered is not None and math.isfinite(recovered) and recovered >= 0
        next_low_scale = recovered <= TRANSITION_M if good else used_low_scale
        # A slope transition invalidates the old frequency estimate: acquire
        # under the new transmitter slope rather than reinterpret old samples.
        self.tracker = FrequencyTracker(self.config["tracker"]) if next_low_scale != used_low_scale else candidate
        self.low_scale = next_low_scale
        self.last = dict(seconds=seconds, range_m=recovered if good else None,
                         data_good=good, high_scale=not used_low_scale,
                         next_high_scale=not next_low_scale,
                         slope_hz_s=slope, echo_beat_hz=beat, echo_doppler_hz=true_doppler,
                         compensation_hz=compensation, compensation_good=compensation_good,
                         tracker=tracked)
        return copy.deepcopy(self.last)

    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config), last=copy.deepcopy(self.last),
                    flight_calibration_verified=False,
                    model="nominal sweep-averaged FM altimeter with D1/D2 compensation; no flyback circuit")
