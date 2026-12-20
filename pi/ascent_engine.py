"""Configured retained-engine bench with explicit post-separation command acquisition.

The off/on interlock is a simulator policy, not Apollo relay-circuit emulation.
"""
import math,copy


class AscentEngine:
    def __init__(self, config):
        if not isinstance(config, dict) or set(config)-{'ignition_delay_s','shutdown_delay_s','command_acquisition','command_faults'} != {'thrust_n', 'isp_s', 'control', 'provenance'}:
            raise ValueError('Complete ascent-engine configuration required')
        for key in ('thrust_n', 'isp_s'):
            if type(config[key]) not in (int, float) or not math.isfinite(config[key]):
                raise ValueError('Finite ascent-engine parameters required')
        if not 0 < config['thrust_n'] <= 100000 or not 1 <= config['isp_s'] <= 1000:
            raise ValueError('Ascent-engine parameters outside bench range')
        if config['control'] not in ('pgns', 'ags', 'selected'):
            raise ValueError('Ascent control must be pgns, ags or selected')
        if not isinstance(config['provenance'], str) or not config['provenance'].strip():
            raise ValueError('Ascent-engine provenance required')
        for key in ('ignition_delay_s','shutdown_delay_s'):
            value=config.get(key,0.)
            if type(value) not in (int,float) or not math.isfinite(value) or not 0<=value<=10:
                raise ValueError('Finite ascent-engine delays from zero to ten seconds required')
        if config.get('command_acquisition','off_then_on') not in ('off_then_on','maintained_on'):
            raise ValueError('Unknown ascent-engine command acquisition')
        faults=config.get('command_faults',{})
        if not isinstance(faults,dict) or set(faults)-{'on','off'} or any(v not in ('normal','stuck_asserted','stuck_deasserted') for v in faults.values()):raise ValueError('Known APS command-contact faults required')
        self.command_contacts=None
        self.maintained_on = False
        self.seconds=0.;self.requested_enabled=False;self.valve_enabled=False;self.pending_transition=None
        self.config = copy.deepcopy(config)
        self.authority = None
        self.ready = False
        self.connected = False
        self.force = self.burned = 0.
        self.conflicting = False

    def step(self, dt, ags, lm, armed, fuel, connected):
        if (type(dt) not in (int, float) or not math.isfinite(dt) or not 0 < dt <= .020000001
                or type(fuel) not in (int, float) or not math.isfinite(fuel) or fuel < 0
                or type(armed) is not bool or type(connected) is not bool
                or type(ags) is not int or not 0 <= ags <= 0o777777):
            raise ValueError('Invalid ascent-engine step')
        if not isinstance(lm, dict) or any(type(lm.get(k)) is not int or not 0 <= lm[k] <= 0o77777 for k in ('channel30', 'channel11')):
            raise ValueError('Updated LM telemetry required for ascent propulsion')
        selected = 'ags' if lm['channel30'] & 0o1000 else 'pgns'
        authority = selected if self.config['control'] == 'selected' else self.config['control']
        authorized = selected == authority
        if authority == 'pgns':
            on, off = bool(lm['channel11'] & 0o10000), bool(lm['channel11'] & 0o20000)
        else:
            on, off = not bool(ags & 0o2000), not bool(ags & 0o1000)
        raw_on,raw_off=on,off
        def contact(name,value):
            fault=self.config.get('command_faults',{}).get(name,'normal')
            return value if fault=='normal' else fault=='stuck_asserted'
        on,off=contact('on',on),contact('off',off)
        if self.config.get('command_faults') or self.command_contacts is not None:self.command_contacts=dict(raw_on=raw_on,raw_off=raw_off,effective_on=on,effective_off=off,faults=copy.deepcopy(self.config['command_faults']))
        # Losing selection/connection invalidates the previously acquired command.
        ready = self.ready if connected and authorized and self.authority == authority and self.connected else False
        if connected and authorized and off and not on:
            ready = True
        enabled = connected and authorized and ready and armed and not (lm['channel30'] & 4) and on and not off
        if self.config.get('command_acquisition') == 'maintained_on':
            # LM Operations Handbook, figure 2.1-19: a positive engine-on
            # command is maintained when the initiating command is interrupted.
            # Authority transfer/reset behavior below is a conservative explicit
            # engineering policy, not a claim of complete relay emulation.
            gates = connected and authorized and armed and not (lm['channel30'] & 4)
            held = self.maintained_on if self.authority == authority and self.connected else False
            self.maintained_on = bool(gates and not off and (on or held))
            ready = self.maintained_on
            enabled = self.maintained_on
        # A disconnected physical engine cannot act on the retained vehicle.
        # Connected engine ON/OFF commands retain the configured valve impulse.
        if not connected:
            self.requested_enabled=False;self.valve_enabled=False;self.pending_transition=None
        if enabled!=self.requested_enabled:
            self.requested_enabled=enabled
            delay=self.config.get('ignition_delay_s' if enabled else 'shutdown_delay_s',0.)
            self.pending_transition=(self.seconds+delay,enabled) if enabled!=self.valve_enabled else None
        end=self.seconds+dt;on_time=dt if self.valve_enabled else 0.
        if self.pending_transition and self.pending_transition[0]<=end:
            at,value=self.pending_transition
            before=max(0.,min(dt,at-self.seconds))
            on_time=(before if self.valve_enabled else 0.)+(dt-before if value else 0.)
            self.valve_enabled=value;self.pending_transition=None
        self.seconds=end
        impulse=min(self.config['thrust_n']*on_time,fuel*self.config['isp_s']*9.80665)
        burned = impulse / (self.config['isp_s'] * 9.80665)
        self.authority = authority
        self.ready = ready
        self.connected = connected and authorized
        self.conflicting = on and off
        self.force = impulse / dt
        self.burned += burned
        return self.force, burned

    def snapshot(self):
        return dict(**({'command_contacts':copy.deepcopy(self.command_contacts)} if self.command_contacts is not None else {}),control=self.config['control'], authority=self.authority,
                    connected=self.connected, command_acquired=self.ready,
                    conflicting_commands=self.conflicting, average_thrust_n=self.force,
                    burned_kg=self.burned, response_model='configured delayed-step fixed thrust',
                    requested_enabled=self.requested_enabled,valve_enabled=self.valve_enabled,
                    pending_transition=list(self.pending_transition) if self.pending_transition else None,
                    command_interlock=('maintained positive ON; OFF dominates; authority transfer resets' if self.config.get('command_acquisition') == 'maintained_on' else 'simulator off-then-on acquisition after release or authority change'),
                    **({'maintained_on':self.maintained_on} if self.config.get('command_acquisition') == 'maintained_on' else {}),
                    flight_calibration_verified=False, provenance=self.config['provenance'])
