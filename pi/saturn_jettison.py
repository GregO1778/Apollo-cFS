"""S-IVB ullage-package jettison circuit with explicit bench parameters.

AS-512 GFP_DATA_PACK uses 144 charge, 032 fire, 134 charge reset and
053 fire reset (octal). The ideal RC firing circuit is configurable, not an
AS-512 electrical calibration. This models inert hardware jettison, not solid
motor combustion, redundant wiring, squib chemistry or pyro shock.
"""
import copy,math

COMMANDS = {0o144: ('charge', True), 0o32: ('fire', True),
            0o134: ('charge', False), 0o53: ('fire', False)}
NAME = 'SIVB_ULLAGE_PACK'


def positive(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError('Positive finite jettison ' + name + ' required')
    return float(value)


class UllageJettison:
    def __init__(self, config):
        fields = {'mass_kg', 'supply_v', 'capacitance_f', 'charge_resistance_ohm',
                  'leak_resistance_ohm', 'minimum_fire_energy_j', 'release_delay_s', 'provenance'}
        if not isinstance(config, dict) or set(config)-{'hardware'} != fields:
            raise ValueError('Complete explicit jettison circuit parameters required')
        if not isinstance(config['provenance'], str) or not config['provenance'].strip():
            raise ValueError('Jettison parameter provenance required')
        if 'hardware' in config:
            h=config['hardware'];flags={'powered','failed_charge','failed_fire','shorted_charge','shorted_fire'}
            if not isinstance(h,dict) or set(h)!=flags|{'provenance'} or any(type(h[k]) is not bool for k in flags) or not isinstance(h['provenance'],str) or not h['provenance'].strip():raise ValueError('Explicit jettison supply and contact fault definition required')
            if any(h['failed_'+k] and h['shorted_'+k] for k in ('charge','fire')):raise ValueError('Contradictory jettison contact faults')
        self.config = copy.deepcopy(config)
        for key in fields - {'provenance'}:
            self.config[key] = positive(config[key], key)
        c = self.config
        # Charge supply and leakage are parallel branches into the capacitor.
        self.ceiling = c['supply_v'] / (1 + c['charge_resistance_ohm']/c['leak_resistance_ohm'])
        self.charge_tau = c['capacitance_f'] / (1/c['charge_resistance_ohm'] + 1/c['leak_resistance_ohm'])
        self.leak_tau = c['capacitance_f'] * c['leak_resistance_ohm']
        self.threshold = math.sqrt(2*c['minimum_fire_energy_j']/c['capacitance_f'])
        if not all(math.isfinite(v) and v > 0 for v in (self.ceiling, self.charge_tau, self.leak_tau, self.threshold)):
            raise ValueError('Jettison derived circuit parameters overflow or underflow')
        maximum_energy = .5*c['capacitance_f']*(self.ceiling*self.ceiling)
        if not math.isfinite(maximum_energy) or maximum_energy <= 0:
            raise ValueError('Jettison energy calculation overflows or underflows')
        if self.threshold >= self.ceiling:
            raise ValueError('Jettison firing energy cannot be reached by supply')
        self.seconds = 0.
        self.voltage = 0.
        self.charge = False
        self.fire = False
        self.fired_at = None
        self.release_due = None
        self.released = False
        self.delivered_energy_j = 0.

    @property
    def mass(self):
        return 0. if self.released else self.config['mass_kg']

    def _fire(self):
        if self.fired_at is None and self.actual('fire') and self.voltage >= self.threshold*(1-1e-12):
            self.fired_at = self.seconds
            self.delivered_energy_j = .5*self.config['capacitance_f']*self.voltage**2
            self.voltage = 0.
            self.release_due = self.seconds + self.config['release_delay_s']

    def actual(self,name):
        h=self.config.get('hardware')
        return getattr(self,name) if h is None else h['powered'] and not h['failed_'+name] and (getattr(self,name) or h['shorted_'+name])

    def command(self, address):
        if type(address) is not int or address not in COMMANDS:
            return False
        name, level = COMMANDS[address]
        if 'hardware' not in self.config or self.config['hardware']['powered']:setattr(self, name, level)
        self._fire()
        return True

    def next_transition(self):
        if self.released:
            return None
        if self.release_due is not None:
            return self.release_due
        if self.actual('fire') and self.fired_at is None:
            if self.voltage >= self.threshold:
                return self.seconds
            if not self.actual('charge'):return None
            # Exact charging time to firing energy, not a slice-end event.
            return self.seconds + self.charge_tau*math.log((self.ceiling-self.voltage)/(self.ceiling-self.threshold))
        return None

    def advance(self, seconds):
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or not self.seconds <= seconds <= self.seconds+.02000001:
            raise ValueError('Monotone jettison slices of at most 20 ms required')
        while self.seconds < seconds:
            transition = self.next_transition()
            end = min(seconds, transition) if transition is not None else seconds
            dt = end-self.seconds
            if self.fired_at is None:
                target = self.ceiling if self.actual('charge') else 0.
                tau = self.charge_tau if self.actual('charge') else self.leak_tau
                self.voltage = target+(self.voltage-target)*math.exp(-dt/tau)
            self.seconds = end
            self._fire()
            if self.release_due is not None and self.seconds >= self.release_due:
                self.released = True
            if dt == 0 and not self.released and self.fired_at is None:
                raise ValueError('Unresolved jettison circuit transition')

    def snapshot(self):
        return dict(**({'hardware':copy.deepcopy(self.config['hardware']),'actual_charge':self.actual('charge'),'actual_fire':self.actual('fire')} if 'hardware' in self.config else {}),seconds=self.seconds, voltage_v=self.voltage, charge=self.charge,
                    fire=self.fire, fired_at=self.fired_at, release_due=self.release_due,
                    released=self.released, mass_kg=self.mass, delivered_energy_j=self.delivered_energy_j,
                    flight_calibration_verified=False)
