"""S-II per-engine hydraulic work reserve and accumulator unlock.

SA-507 printed 5-11: engine-driven LOX turbopump hydraulic pump, 8 gpm
at 3500 psig, independent outboard circuits. AS-512 SII/115 unlocks
accumulators. Work storage, leakage, work/radian and pressure-to-rate law
are explicit engineering estimates. Center engine has no gimbal demand.
"""
import copy,math
COMMANDS={0o115}
class SiiHydraulics:
    def __init__(self,c):
        numeric={'capacity_j','initial_fraction','pump_w','leak_w','work_j_rad'}
        if not isinstance(c,dict) or set(c)!=numeric|{'powered','failed_pumps','provenance'}:raise ValueError('Complete hydraulic definition required')
        for k in numeric:
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<0 or k not in ('initial_fraction','leak_w') and c[k]==0:raise ValueError('Finite hydraulic parameters required')
        if c['initial_fraction']>1 or type(c['powered']) is not bool:raise ValueError('Bounded initial reserve and explicit power required')
        if not isinstance(c['failed_pumps'],list) or len(set(c['failed_pumps']))!=len(c['failed_pumps']) or any(type(i) is not int or not 0<=i<5 for i in c['failed_pumps']):raise ValueError('Known unique failed pumps required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Hydraulic estimate provenance required')
        self.config=copy.deepcopy(c);self.energy=[c['capacity_j']*c['initial_fraction']]*5;self.budget=[0.]*5;self.seconds=0.;self.unlocked=False;self.events=[];self.input_j=[0.]*5;self.used_j=[0.]*5;self.lost_j=[0.]*5
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Hydraulic selector requires current epoch')
        if self.config['powered']:self.unlocked=True
        self.events.append(dict(seconds=seconds,address=address,unlocked=self.unlocked));return True
    def advance(self,seconds,fractions):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Hydraulics requires monotone 20 ms slice')
        if not isinstance(fractions,list) or len(fractions)!=5 or any(type(f) not in (int,float) or not math.isfinite(f) or not 0<=f<=1 for f in fractions):raise ValueError('Five physical pump drive fractions required')
        dt=seconds-self.seconds;c=self.config
        for i,f in enumerate(fractions):
            added=c['pump_w']*f*dt if i not in c['failed_pumps'] else 0.
            total=self.energy[i]+added;spill=max(0.,total-c['capacity_j']);leak=min(c['leak_w']*dt,total-spill)
            self.energy[i]=total-spill-leak;self.input_j[i]+=added;self.lost_j[i]+=spill+leak
            self.budget[i]=self.energy[i] if self.unlocked else min(self.energy[i],added)
        self.seconds=seconds
    def time_fraction(self,index,dt,maximum_rate):
        c=self.config
        if not c['powered'] or not self.budget[index]:return 0.
        return min(1.,math.sqrt(self.energy[index]/c['capacity_j']),self.budget[index]/(c['work_j_rad']*maximum_rate*dt)) if dt and maximum_rate else 0.
    def consume(self,index,angle_change):
        if type(angle_change) not in (int,float) or not math.isfinite(angle_change) or angle_change<0:raise ValueError('Finite hydraulic movement required')
        work=angle_change*self.config['work_j_rad']
        if work>self.budget[index]+1e-8:raise ValueError('Hydraulic work exceeds available reserve')
        self.energy[index]=max(0.,self.energy[index]-work);self.budget[index]=max(0.,self.budget[index]-work);self.used_j[index]+=work
    def snapshot(self):return dict(seconds=self.seconds,unlocked=self.unlocked,reserve_j=self.energy[:],input_j=self.input_j[:],used_j=self.used_j[:],lost_j=self.lost_j[:],events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate():return dict(capacity_j=24000.,initial_fraction=1.,pump_w=3500*6894.757293168*8*.003785411784/60,leak_w=1.,work_j_rad=10000.,powered=True,failed_pumps=[],provenance='SA-507 5-11 nominal pump 8 gpm/3500 psig; AS-512 unlock command; lumped 24 kJ reserve, 1 W leakage and 10 kJ/rad are documented engineering estimates')
