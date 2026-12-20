"""Two configurable S-IVB APS ullage engines, driven by AS-512 selectors.

GFP_DATA_PACK S.TTB5/TB6: 136/176 engine 1 on/off; 066/046 engine 2.
Propellant is lumped per module. Optional attitude jets draw from the same
inventory; feed electronics and settling qualification remain separate.
"""
import copy,math
COMMANDS={0o136:(0,True),0o176:(0,False),0o66:(1,True),0o46:(1,False)}


class SaturnUllage:
    def __init__(self,configuration):
        if not isinstance(configuration,list) or len(configuration)!=2:raise ValueError('Two explicit ullage modules required')
        keys={'propellant_kg','thrust_n','flow_kg_s','rise_s','fall_s'};self.engines=[]
        for row in configuration:
            if not isinstance(row,dict) or set(row)-keys-{'attitude_engines','hardware'} or keys-set(row):raise ValueError('Complete ullage parameters required')
            if 'hardware' in row:
                h=row['hardware'];indices=set(range(4 if 'attitude_engines' in row else 1))
                if not isinstance(h,dict) or set(h)!={'powered','failed_closed','failed_open','provenance'} or type(h['powered']) is not bool or not isinstance(h['provenance'],str) or not h['provenance'].strip():raise ValueError('Explicit ullage valve supply and fault provenance required')
                for k in ('failed_closed','failed_open'):
                    if not isinstance(h[k],list) or any(type(i) is not int or i not in indices for i in h[k]) or len(set(h[k]))!=len(h[k]):raise ValueError('Unique valid ullage valve faults required')
                if set(h['failed_closed'])&set(h['failed_open']):raise ValueError('Contradictory ullage valve faults')
            if any(type(row[k]) not in (int,float) or not math.isfinite(row[k]) or row[k]<=0 for k in keys):raise ValueError('Positive finite ullage parameters required')
            if not math.isfinite(row['thrust_n']/row['flow_kg_s']):raise ValueError('Ullage exhaust velocity overflow')
            self.engines.append(dict(config=copy.deepcopy(row),propellant=row['propellant_kg'],command=False,fraction=0.,impulse=0.,burned=0.,starts=0))
            if 'attitude_engines' in row:
                jets=row['attitude_engines']
                if not isinstance(jets,list) or len(jets)!=3:raise ValueError('Three attitude engines per APS module required')
                self.engines[-1]['attitude']=[]
                for jet in jets:
                    if not isinstance(jet,dict) or set(jet)!=keys-{'propellant_kg'}:raise ValueError('Complete attitude engine parameters required')
                    if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in jet.values()):raise ValueError('Positive finite attitude engine parameters required')
                    if not math.isfinite(jet['thrust_n']/jet['flow_kg_s']):raise ValueError('Attitude exhaust velocity overflow')
                    self.engines[-1]['attitude'].append(dict(config=copy.deepcopy(jet),command=False,fraction=0.,impulse=0.,burned=0.,starts=0))
        if sum('attitude' in e for e in self.engines) not in (0,2):raise ValueError('Configure attitude engines in both APS modules')
        self.initial_mass=self.mass
        if not math.isfinite(self.initial_mass):raise ValueError('Ullage mass overflow')

    @property
    def mass(self):return sum(e['propellant'] for e in self.engines)
    @property
    def burned(self):return sum(e['burned']+sum(j['burned'] for j in e.get('attitude',[])) for e in self.engines)
    @property
    def impulse(self):return sum(e['impulse']+sum(j['impulse'] for j in e.get('attitude',[])) for e in self.engines)

    def command(self,address):
        if type(address) is not int or address not in COMMANDS:return False
        index,on=COMMANDS[address];e=self.engines[index]
        if on and e['propellant']<=0:raise ValueError('Ullage ignition on exhausted module')
        if on and not e['command']:e['starts']+=1
        e['command']=on;return True

    @staticmethod
    def drive(module,engine,index):
        h=module['config'].get('hardware')
        if h is None:return engine['command']
        # A mechanically stuck-open valve can flow without coil power. Healthy
        # valves spring closed on supply loss; the requested contact is retained.
        return index in h['failed_open'] or h['powered'] and index not in h['failed_closed'] and engine['command']

    def advance(self,dt):
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<=dt<=.02000001:raise ValueError('Ullage interval must be at most 20 ms')
        for e in self.engines:
            if 'attitude' in e:
                self._shared_advance(e,dt)
                continue
            c=e['config'];drive=self.drive(e,e,0);target=float(drive);tau=c['rise_s'] if drive else c['fall_s']
            def response(t):return target+(e['fraction']-target)*math.exp(-t/tau),target*t+(e['fraction']-target)*tau*(-math.expm1(-t/tau))
            fraction,integral=response(dt);burn=integral*c['flow_kg_s']
            if burn>=e['propellant']:
                # Impulse at exact shared mass-flow exhaustion; no pressure or
                # line inventory is invented after the propellant is gone.
                burn=e['propellant'];fraction=0.;e['command']=False
            e['propellant']-=burn;e['burned']+=burn;e['impulse']+=burn*c['thrust_n']/c['flow_kg_s'];e['fraction']=fraction
        if not math.isclose(self.mass+self.burned,self.initial_mass,rel_tol=1e-12,abs_tol=1e-12):raise ValueError('Ullage mass conservation failure')

    @staticmethod
    def _shared_advance(module,dt):
        burners=[module]+module['attitude']
        def response(t):
            values=[]
            for index,e in enumerate(burners):
                c=e['config'];drive=SaturnUllage.drive(module,e,index);target=float(drive);tau=c['rise_s'] if drive else c['fall_s']
                fraction=target+(e['fraction']-target)*math.exp(-t/tau)
                integral=target*t+(e['fraction']-target)*tau*(-math.expm1(-t/tau))
                values.append((fraction,max(0.,integral*c['flow_kg_s'])))
            return values
        values=response(dt);required=sum(m for _,m in values);empty=required>=module['propellant']
        if empty and required:
            lo,hi=0.,dt
            for _ in range(52):
                mid=(lo+hi)/2
                if sum(m for _,m in response(mid))<=module['propellant']:lo=mid
                else:hi=mid
            values=response(lo);required=sum(m for _,m in values)
        for e,(fraction,burn) in zip(burners,values):
            e['burned']+=burn;e['impulse']+=burn*e['config']['thrust_n']/e['config']['flow_kg_s']
            e['fraction']=0. if empty else fraction
        module['propellant']=0. if empty else max(0.,module['propellant']-required)

    def snapshot(self):
        return dict(engines=[dict({k:v for k,v in copy.deepcopy(e).items() if k!='config'},**({'hardware':copy.deepcopy(e['config']['hardware']),'actual_drives':[self.drive(e,x,i) for i,x in enumerate([e]+e.get('attitude',[]))]} if 'hardware' in e['config'] else {})) for e in self.engines],
                    mass_kg=self.mass,consumed_mass_kg=self.burned,impulse_ns=self.impulse,
                    flight_calibration_verified=False,propellant_settling_verified=False)
