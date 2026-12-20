"""Selector-driven, inventory-limited S-IVB CVS engineering reconstruction.

The supplied curve represents regulated mean thrust, not instantaneous tank
pressure. Coil OFF releases power without reversing a latched valve. No vent
epoch is forced from a historical trajectory or a flight-program timer.
"""
import copy,math
from reference_frames import vector

COMMANDS={0o12:'orifice_open_on',0o113:'orifice_open_off',
          0o145:'override_open_on',0o105:'override_open_off',
          0o131:'close_on',0o11:'close_off'}

class ContinuousVent:
    def __init__(self,config):
        keys={'thrust_curve','exhaust_velocity_m_s','location_body_m','direction_body','provenance'}
        if not isinstance(config,dict) or set(config)-{'hardware'}!=keys:raise ValueError('Complete CVS configuration required')
        h=config.get('hardware')
        if h is not None:
            if not isinstance(h,dict) or set(h)!={'powered','failed_coils','stuck','provenance'} or type(h['powered']) is not bool or not isinstance(h['failed_coils'],list) or any(x not in COMMANDS.values() for x in h['failed_coils']) or len(set(h['failed_coils']))!=len(h['failed_coils']) or not isinstance(h['stuck'],dict) or set(h['stuck'])!={'orifice','override'} or any(x not in ('healthy','open','closed') for x in h['stuck'].values()) or not isinstance(h['provenance'],str) or not h['provenance'].strip():raise ValueError('Complete explicit CVS power, coil faults and mechanical jams required')
        elif 'hardware' in config:raise ValueError('Explicit CVS hardware cannot be null')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('CVS provenance required')
        speed=config['exhaust_velocity_m_s']
        if type(speed) not in (int,float) or not math.isfinite(speed) or speed<=0:raise ValueError('Positive finite CVS exhaust speed required')
        vector(config['location_body_m'],3,'CVS mount');direction=vector(config['direction_body'],3,'CVS direction')
        if abs(math.hypot(*direction)-1)>1e-12:raise ValueError('Unit CVS thrust direction required')
        curve=config['thrust_curve']
        if not isinstance(curve,list) or len(curve)<2:raise ValueError('CVS curve requires at least two knots')
        previous=-1
        for row in curve:
            if not isinstance(row,list) or len(row)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) or v<0 for v in row):raise ValueError('Finite nonnegative CVS knots required')
            if row[0]<=previous:raise ValueError('Ordered CVS knot times required')
            previous=row[0]
        if curve[0][0]!=0:raise ValueError('CVS curve must start at valve opening')
        self.config=copy.deepcopy(config);self.orifice=False;self.override=False
        self.seconds=0.;self.open_epoch=None;self.impulse=0.;self.vented=0.;self.events=[]
        if self.open:self.open_epoch=0.

    @property
    def open(self):
        h=self.config.get('hardware')
        def actual(name):
            fault=h['stuck'][name] if h else 'healthy'
            return getattr(self,name) if fault=='healthy' else fault=='open'
        return actual('orifice') and actual('override')

    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS or type(seconds) not in (int,float) or seconds!=self.seconds:raise ValueError('CVS command must share plant epoch')
        was=self.open
        h=self.config.get('hardware');energized=not h or h['powered'] and COMMANDS[address] not in h['failed_coils']
        if energized:
            if address==0o12:self.orifice=True
            elif address==0o145:self.override=True
            elif address==0o131:self.orifice=False
        if self.open and not was:self.open_epoch=seconds
        if not self.open:self.open_epoch=None
        self.events.append(dict(seconds=seconds,address=address,contact=COMMANDS[address],open=self.open))

    def thrust(self,age):
        points=self.config['thrust_curve']
        for a,b in zip(points,points[1:]):
            if age<=b[0]:return a[1]+(b[1]-a[1])*(age-a[0])/(b[0]-a[0])
        return points[-1][1]

    def advance(self,seconds,available_fuel):
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in (seconds,available_fuel)) or seconds<self.seconds or available_fuel<0:raise ValueError('Finite monotone vent epoch and inventory required')
        impulse=0.
        if self.open and self.open_epoch is None:self.open_epoch=self.seconds
        elif not self.open:self.open_epoch=None
        if self.open:
            start=self.seconds-self.open_epoch;end=seconds-self.open_epoch
            knots=[start]+[r[0] for r in self.config['thrust_curve'] if start<r[0]<end]+[end]
            impulse=sum((b-a)*(self.thrust(a)+self.thrust(b))/2 for a,b in zip(knots,knots[1:]))
        mass=min(available_fuel,impulse/self.config['exhaust_velocity_m_s'])
        self.vented+=mass;self.impulse+=mass*self.config['exhaust_velocity_m_s'];self.seconds=seconds
        return mass

    def snapshot(self):
        return dict(**({'hardware':copy.deepcopy(self.config['hardware'])} if 'hardware' in self.config else {}),seconds=self.seconds,open=self.open,orifice_open=self.orifice,
                    override_open=self.override,open_epoch=self.open_epoch,
                    vented_kg=self.vented,impulse_ns=self.impulse,events=copy.deepcopy(self.events),
                    configuration=copy.deepcopy(self.config),flight_calibration_verified=False,
                    limitations=['Regulated mean-flow approximation; no pressure cycling, gas/liquid split, thermal state or independent valve travel feedback'])
