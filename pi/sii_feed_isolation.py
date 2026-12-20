"""Estimated S-II feed isolation and start-limiter interface.

SA-507 section 5: spring-open prevalves; LOX closes 300 ms and LH2
425 ms after engine shutdown. AS-512 selector identities define contacts.
The lockout policy, limiter threshold and initial conditioning are explicit
engineering estimates. This does not model tank pressure or thermal flow.
"""
import copy, math
COMMANDS={0o54:'recirculation_off',0o134:'chilldown_close',0o75:'limiter_arm',0o55:'limiter_reset',0o122:'lockout_reset',0o126:'close_arm'}
class SiiFeedIsolation:
    def __init__(self,c):
        if set(c)!={'powered','pneumatic','failed_open','failed_closed','minimum_start_fraction','provenance'}:raise ValueError('Complete S-II feed isolation definition required')
        if any(type(c[k]) is not bool for k in ('powered','pneumatic')):raise ValueError('Explicit electrical and pneumatic power required')
        for key in ('failed_open','failed_closed'):
            if not isinstance(c[key],list) or len(set(c[key]))!=len(c[key]) or any(type(i) is not int or not 0<=i<5 for i in c[key]):raise ValueError('Unique engine valve fault indices required')
        if set(c['failed_open'])&set(c['failed_closed']):raise ValueError('Conflicting valve faults')
        x=c['minimum_start_fraction']
        if type(x) not in (int,float) or not math.isfinite(x) or not 0<x<=1 or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Finite limiter threshold and provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.close_armed=False;self.lockout=True;self.limiter=False
        self.recirculation=True;self.chilldown=True;self.closed=[[False,False] for _ in range(5)];self.due=[None]*5;self.tripped=[False]*5;self.events=[]
    def command(self,address,seconds):
        if address not in COMMANDS:return False
        if not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact S-II feed boundary required')
        action=COMMANDS[address]
        if self.config['powered']:
            if action=='recirculation_off':self.recirculation=False
            elif action=='chilldown_close':self.chilldown=False
            elif action=='limiter_arm':self.limiter=True
            elif action=='limiter_reset':self.limiter=False
            elif action=='lockout_reset':self.lockout=False
            elif action=='close_arm':self.close_armed=True
        self.events.append(dict(seconds=seconds,address=address,action=action,powered=self.config['powered']));return True
    def shutdown(self,indices):
        if self.close_armed and not self.lockout:
            for i in indices:
                if self.due[i] is None:self.due[i]=self.seconds
    def advance(self,seconds,fractions,commands):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone 20 ms feed boundary required')
        if len(fractions)!=5 or len(commands)!=5 or any(type(x) not in (int,float) or not math.isfinite(x) or not 0<=x<=1 for x in fractions) or any(type(x) is not bool for x in commands):raise ValueError('Five physical chamber fractions and commands required')
        self.seconds=seconds;trips=[]
        for i in range(5):
            if self.limiter and self.config['powered'] and commands[i] and fractions[i]<self.config['minimum_start_fraction'] and not self.tripped[i]:
                self.tripped[i]=True;trips.append(i);self.events.append(dict(seconds=seconds,event='start_limiter_trip',engine=i))
            if self.due[i] is not None:
                self.closed[i]=[seconds-self.due[i]+1e-12>=delay for delay in (.3,.425)]
        return trips
    def feed_available(self,i):
        if i in self.config['failed_closed']:return False
        if i in self.config['failed_open'] or not self.config['powered'] or not self.config['pneumatic']:return True
        return not any(self.closed[i])
    def snapshot(self):
        return dict(seconds=self.seconds,close_armed=self.close_armed,lockout=self.lockout,limiter=self.limiter,recirculation=self.recirculation,chilldown=self.chilldown,closed=copy.deepcopy(self.closed),closure_epochs=self.due[:],tripped=self.tripped[:],feed_available=[self.feed_available(i) for i in range(5)],events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False,limitations=['Recirculation/chilldown contacts recorded only; thermal and fluid behavior not implemented','Start limiter and lockout policies are engineering estimates'])
def estimate():return dict(powered=True,pneumatic=True,failed_open=[],failed_closed=[],minimum_start_fraction=.2,provenance='SA507 S-II spring-open feed isolation and 300/425 ms shutdown delays; AS512 selector contacts; lockout policy and 20 percent start threshold are engineering estimates, not flight calibration')
