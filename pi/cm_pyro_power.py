"""Estimated independent firing-energy stores for the two CM/SM circuits.

Held firing contacts, first-order charge/discharge and threshold ignition are
explicit engineering estimates, not recovered Apollo cartridge/bus behavior.
The configured healthy powered delay is preserved exactly from zero charge.
"""
import copy
import math


class CmPyroPower:
    def __init__(self, circuits, response):
        if not isinstance(response, dict) or set(response) != {'threshold', 'discharge_tau_s', 'provenance'}:
            raise ValueError('Explicit firing-energy response required')
        for key in ('threshold', 'discharge_tau_s'):
            x = response[key]
            if type(x) not in (int, float) or not math.isfinite(x) or x <= 0:
                raise ValueError('Positive finite firing-energy coefficients required')
        if response['threshold'] >= 1 or not isinstance(response['provenance'], str) or not response['provenance'].strip():
            raise ValueError('Threshold below one and engineering provenance required')
        if not isinstance(circuits, dict) or set(circuits) != {'1', '2'}:
            raise ValueError('Both independent circuits required')
        self.response = copy.deepcopy(response); self.seconds = 0.; self.events = []
        self.channels = {}
        for name, c in circuits.items():
            if not isinstance(c, dict) or set(c) != {'powered', 'failed', 'delay_s'} or any(type(c[k]) is not bool for k in ('powered', 'failed')):
                raise ValueError('Explicit circuit power and failure required')
            if type(c['delay_s']) not in (int, float) or not math.isfinite(c['delay_s']) or c['delay_s'] <= 0:
                raise ValueError('Positive circuit charging delay required')
            self.channels[name] = dict(**c, charge=0., commanded_at=None, fired_at=None, deadline_s=None)

    def _reschedule(self, channel):
        channel['deadline_s'] = None
        if channel['fired_at'] is not None or channel['failed'] or not channel['powered'] or channel['commanded_at'] is None:
            return
        remaining = channel['delay_s']*(1-math.log1p(-channel['charge'])/math.log1p(-self.response['threshold']))
        channel['deadline_s'] = self.seconds + max(0., remaining)

    def _boundary(self, seconds):
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or abs(seconds-self.seconds) > 1e-8:
            raise ValueError('Supply/contact change must use the current physical boundary')

    def command(self, circuit, seconds):
        self._boundary(seconds)
        if type(circuit) is not int or circuit not in (1, 2):
            raise ValueError('Known firing circuit required')
        channel = self.channels[str(circuit)]
        if channel['commanded_at'] is None:
            channel['commanded_at'] = seconds
            self._reschedule(channel)
            self.events.append(dict(seconds=seconds, circuit=circuit, event='fire_contact_latched'))

    def set_power(self, circuit, powered, seconds):
        self._boundary(seconds)
        if type(circuit) is not int or circuit not in (1, 2) or type(powered) is not bool:
            raise ValueError('Known circuit and explicit supply state required')
        channel = self.channels[str(circuit)]
        if channel['powered'] != powered:
            channel['powered'] = powered
            self._reschedule(channel)
            self.events.append(dict(seconds=seconds, circuit=circuit, event='power_restored' if powered else 'power_lost'))

    def deadlines(self):
        result = {}
        for name, c in self.channels.items():
            if c['fired_at'] is not None:
                result[name] = c['fired_at']
            elif c['deadline_s'] is not None:
                result[name] = c['deadline_s']
        return result

    def advance(self, seconds):
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds < self.seconds:
            raise ValueError('Monotone finite firing-energy epoch required')
        dt = seconds-self.seconds; due = self.deadlines(); threshold = self.response['threshold']
        for name, c in self.channels.items():
            if c['fired_at'] is not None:
                continue
            if name in due and due[name] <= seconds + 1e-12:
                c['charge'] = threshold; c['fired_at'] = due[name]
                self.events.append(dict(seconds=due[name], circuit=int(name), event='igniter_threshold_reached'))
            elif c['powered'] and c['commanded_at'] is not None:
                tau = -c['delay_s']/math.log1p(-threshold)
                c['charge'] = min(1.-1e-15, 1.-(1.-c['charge'])*math.exp(-dt/tau))
            else:
                c['charge'] *= math.exp(-dt/self.response['discharge_tau_s'])
        self.seconds = seconds

    def snapshot(self):
        return dict(seconds=self.seconds, channels=copy.deepcopy(self.channels),
                    events=copy.deepcopy(self.events), response=copy.deepcopy(self.response),
                    flight_calibrated=False, physical_cartridge_model=False)
