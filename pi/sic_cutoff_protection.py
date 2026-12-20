"""Source-sequenced S-IC pressure voting and automatic engine cutoff.

SA-507 manual printed 4-6: three thrust-OK switches, two-of-three voting;
post-tower individual failure shutdown, EDS multiple failure interval, and
late-flight adjacent-outboard protection. AS-512 selectors own the enables.
Sampling delay and ideal pressure thresholds are engineering estimates.
"""
import copy,math
COMMANDS={('SIC',0o142):'automatic',('SIC',0o37):'adjacent',('IU',0o61):'eds',('IU',0o16):'inhibit_arm',('IU',0o36):'inhibit',('IU',0o21):'reset'}
class SicCutoffProtection:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'powered','outboard_order','failed_low_switches','provenance'}:raise ValueError('Complete S-IC protection configuration required')
        if type(c['powered']) is not bool or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit protection power and provenance required')
        order=c['outboard_order']
        if not isinstance(order,list) or len(order)!=4 or len(set(order))!=4 or any(type(x) is not int or not 0<=x<5 for x in order):raise ValueError('Four unique ordered outboard engines required')
        failed=c['failed_low_switches']
        if not isinstance(failed,list) or len(failed)!=5 or any(not isinstance(row,list) or len(row)!=3 or any(type(x) is not bool for x in row) for row in failed):raise ValueError('Five explicit three-switch fault sets required')
        self.config=copy.deepcopy(c);self.enabled=dict(automatic=False,adjacent=False,eds=False,inhibit_arm=False);self.events=[];self.low=[False]*5;self.votes=[[False]*3 for _ in range(5)];self.tripped=set();self.seconds=0.
    def command(self,stage,address,seconds):
        action=COMMANDS.get((stage,address))
        if action is None:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone protection boundary required')
        self.seconds=seconds
        if not self.config['powered']:return True
        if action=='inhibit':
            if self.enabled['inhibit_arm']:self.enabled['eds']=False
        elif action=='reset':self.enabled['eds']=False;self.enabled['inhibit_arm']=False
        else:self.enabled[action]=True
        self.events.append(dict(seconds=seconds,stage=stage,address=address,action=action));return True
    def evaluate(self,seconds,fractions,threshold):
        if not isinstance(fractions,list) or len(fractions)!=5 or any(type(x) not in (int,float) or not math.isfinite(x) or not 0<=x<=1 for x in fractions):raise ValueError('Five bounded engine pressure fractions required')
        if type(threshold) not in (int,float) or not math.isfinite(threshold) or not 0<threshold<1:raise ValueError('Bounded pressure threshold required')
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone protection boundary required')
        self.seconds=seconds
        self.votes=[[fraction<threshold or bad for bad in row] for fraction,row in zip(fractions,self.config['failed_low_switches'])]
        self.low=[sum(row)>=2 for row in self.votes]
        if not self.config['powered']:return []
        cutoff={i for i,low in enumerate(self.low) if low} if self.enabled['automatic'] else set()
        order=self.config['outboard_order'];adjacent=any(self.low[a] and self.low[b] for a,b in zip(order,order[1:]+order[:1]))
        reason=None
        if self.enabled['eds'] and sum(self.low)>=2:cutoff=set(range(5));reason='eds_multiple_engine_failure'
        elif self.enabled['adjacent'] and adjacent:cutoff=set(range(5));reason='adjacent_outboard_failure'
        new=cutoff-self.tripped
        if new:self.events.append(dict(seconds=seconds,event=reason or 'individual_pressure_failure',engines=sorted(new)))
        self.tripped |= cutoff
        return sorted(self.tripped)
    def snapshot(self):return dict(configuration=copy.deepcopy(self.config),enables=dict(self.enabled),pressure_low_votes=copy.deepcopy(self.votes),engine_low=self.low[:],cutoff_engines=sorted(self.tripped),events=copy.deepcopy(self.events),flight_calibrated=False)
def estimate(center=4):
    return dict(powered=True,outboard_order=[i for i in range(5) if i!=center],failed_low_switches=[[False]*3 for _ in range(5)],provenance='SA-507 manual 4-6 architecture and AS-512 selector timing; ideal pressure-switch threshold, 20 ms sampled cutoff, switch faults and engine ordering explicitly estimated')
