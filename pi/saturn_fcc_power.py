"""IU FCC power-off contacts; topology and unpowered response are explicit.

GFP identifies IU133 and IU044 as FCC power-off A/B. It does not establish
contact voting or capacitor discharge constants. Caller chooses any/all trip
logic; this model suppresses outputs and lets filters relax with zero input.
That passive-filter approximation is an engineering estimate, not calibration.
"""
import copy
import math
COMMANDS={0o133:'A',0o44:'B'}

class FccPower:
    def __init__(self,config):
        if not isinstance(config,dict) or set(config)!={'supply','trip_policy','failed_open','failed_closed','provenance'}:
            raise ValueError('Complete FCC power configuration required')
        if type(config['supply']) is not bool or config['trip_policy'] not in ('any','all') or not isinstance(config['provenance'],str) or not config['provenance'].strip():
            raise ValueError('Explicit FCC supply, trip policy and provenance required')
        for name in ('failed_open','failed_closed'):
            v=config[name]
            if not isinstance(v,list) or any(type(x) is not str or x not in ('A','B') for x in v) or len(set(v))!=len(v):
                raise ValueError('Unique FCC contact failures required')
        if set(config['failed_open']) & set(config['failed_closed']):raise ValueError('Conflicting FCC contact failures')
        self.config=copy.deepcopy(config);self.contacts=dict(A=False,B=False);self.seconds=0.;self.events=[]

    @property
    def powered(self):
        asserted=[n in self.config['failed_closed'] or (v and n not in self.config['failed_open']) for n,v in self.contacts.items()]
        trip=(any if self.config['trip_policy']=='any' else all)(asserted)
        return self.config['supply'] and not trip

    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone finite FCC power boundary required')
        self.seconds=seconds;self.contacts[COMMANDS[address]]=True
        self.events.append(dict(seconds=seconds,address=address,powered=self.powered));return True

    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config),contacts=dict(self.contacts),powered=self.powered,seconds=self.seconds,events=copy.deepcopy(self.events),flight_calibrated=False,unpowered_filter_response='zero-input passive relaxation; engineering estimate')
