"""IU redundant overrate contacts, with explicit engineering fault estimates.

SA-507 manual pp. 3-1 and 7-13: three sensors per axis, two-of-three
voting, 20 deg/s roll, 4 deg/s pitch/yaw before S-II and 9.2 thereafter.
AS-512 selectors own inhibit arm/fire and indication switching. This
models the distributor contacts, not the downstream escape sequencer.
"""
import copy
import math

COMMANDS = {0o157, 0o137, 0o117, 0o161, 0o21}
AXES = ('roll', 'pitch', 'yaw')

class EdsRates:
    def __init__(self, configuration):
        c = configuration
        if not isinstance(c, dict) or set(c)-{'sensor_fault_schedule'} != {'powered', 'crew_enabled', 'sensor_faults', 'provenance'}:
            raise ValueError('Complete EDS rate configuration required')
        faults = c['sensor_faults']
        if any(type(c[k]) is not bool for k in ('powered','crew_enabled')) or not isinstance(faults, dict) or set(faults) != set(AXES):
            raise ValueError('Explicit EDS power and three sensor banks required')
        if any(not isinstance(row, list) or len(row) != 3 or any(x not in ('none', 'low', 'high') for x in row) for row in faults.values()):
            raise ValueError('Three explicit sensor faults per axis required')
        if not isinstance(c['provenance'], str) or not c['provenance'].strip():
            raise ValueError('EDS provenance required')
        schedule=c.get('sensor_fault_schedule',[])
        if not isinstance(schedule,list):raise ValueError('Ordered explicit sensor fault schedule required')
        prior=-1.;seen=set()
        for event in schedule:
            if not isinstance(event,dict) or set(event)!={'seconds','axis','channel','fault'}:raise ValueError('Complete scheduled EDS fault required')
            t=event['seconds']
            if type(t) not in (int,float) or not math.isfinite(t) or t<0 or t<prior:raise ValueError('Chronological finite fault epochs required')
            if event['axis'] not in AXES or type(event['channel']) is not int or event['channel'] not in (1,2,3) or event['fault'] not in ('none','low','high'):raise ValueError('Known EDS sensor and fault required')
            key=(t,event['axis'],event['channel'])
            if key in seen:raise ValueError('Conflicting same-boundary sensor settings')
            seen.add(key);prior=t
        self.schedule=copy.deepcopy(schedule);self.next_fault=0
        self.config = copy.deepcopy(c)
        self.seconds = 0.
        self.arm_all = self.arm_roll = False
        self.inhibited = {axis: False for axis in AXES}
        self.indication_switched = dict(A=False, B=False)
        self.votes = {axis: [False] * 3 for axis in AXES}
        self.overrate = {axis: False for axis in AXES}
        self.abort_latched = False
        self.rate_lights = dict(A=False, B=False)
        self.events = []

    def command(self, address, seconds):
        if type(address) is not int or address not in COMMANDS:
            return False
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or abs(seconds-self.seconds) > 1e-8:
            raise ValueError('Exact EDS selector epoch required')
        if self.config['powered']:
            if address == 0o157:
                self.arm_all = True
            elif address == 0o137 and self.arm_all:
                self.inhibited = {axis: True for axis in AXES}
                self.indication_switched['A'] = True
            elif address == 0o117:
                self.arm_roll = True
            elif address == 0o161 and self.arm_roll:
                self.inhibited['roll'] = True
                self.indication_switched['B'] = True
            elif address == 0o21:
                # Reset the inhibit-enable relays, never an irrevocable abort.
                self.arm_all = self.arm_roll = False
        self.events.append(dict(seconds=seconds, address=address, inhibited=dict(self.inhibited)))
        return True

    def advance(self, seconds, rates_rad_s, *, airborne, sii_mode, crew_enabled, platform_failed=False):
        if type(seconds) not in (int, float) or not math.isfinite(seconds) or not self.seconds <= seconds <= self.seconds + .02000001:
            raise ValueError('Monotone 20 ms EDS boundary required')
        if not isinstance(rates_rad_s, (list, tuple)) or len(rates_rad_s) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in rates_rad_s):
            raise ValueError('Three finite physical angular rates required')
        if any(type(x) is not bool for x in (airborne, sii_mode, crew_enabled, platform_failed)):
            raise ValueError('Explicit EDS flight and crew contacts required')
        while self.next_fault<len(self.schedule) and self.schedule[self.next_fault]['seconds']<=seconds:
            event=self.schedule[self.next_fault]
            self.config['sensor_faults'][event['axis']][event['channel']-1]=event['fault']
            self.events.append(dict(seconds=seconds,event='scheduled_sensor_fault_applied',scheduled_seconds=event['seconds'],axis=event['axis'],channel=event['channel'],fault=event['fault']))
            self.next_fault+=1
        thresholds = (20., 9.2 if sii_mode else 4., 9.2 if sii_mode else 4.)
        self.seconds = seconds
        for axis, rate, limit in zip(AXES, rates_rad_s, thresholds):
            actual = abs(math.degrees(rate)) > limit
            self.votes[axis] = [self.config['powered'] and (fault == 'high' or fault == 'none' and actual) for fault in self.config['sensor_faults'][axis]]
            self.overrate[axis] = sum(self.votes[axis]) >= 2
        for channel in self.rate_lights:
            self.rate_lights[channel] = self.config['powered'] and (any(self.overrate.values()) or platform_failed and not self.indication_switched[channel])
        request = airborne and crew_enabled and any(self.overrate[axis] and not self.inhibited[axis] for axis in AXES)
        if request and not self.abort_latched:
            self.abort_latched = True
            self.events.append(dict(seconds=seconds, event='rate_abort_contact_latched', axes=[axis for axis in AXES if self.overrate[axis] and not self.inhibited[axis]]))

    def snapshot(self,*,escape_sequencer_connected=False):
        return dict(**({'applied_scheduled_faults':self.next_fault} if self.schedule else {}),seconds=self.seconds, configuration=copy.deepcopy(self.config),
                    inhibit_arm_all=self.arm_all, inhibit_arm_roll=self.arm_roll,
                    inhibited=dict(self.inhibited), indication_switched=dict(self.indication_switched),
                    sensor_votes=copy.deepcopy(self.votes), overrate=dict(self.overrate),
                    rate_lights=dict(self.rate_lights), abort_contact_latched=self.abort_latched,
                    events=copy.deepcopy(self.events), escape_sequencer_connected=escape_sequencer_connected,
                    flight_calibrated=False)

def estimate():
    return dict(powered=True, crew_enabled=True, sensor_faults={axis: ['none'] * 3 for axis in AXES},
                provenance='SA-507 three-axis triple redundant rate voting and nominal thresholds; AS512 inhibit sequencing; ideal sensors, 20 ms sampling, relay persistence and fault polarities are explicit engineering estimates')
