"""Configurable Saturn propulsion/staging component bench, not flight calibration.

Selector addresses come from AS-512 GFP_DATA_PACK. Tank contents, response
constants and thrust must be supplied. This model has no trajectory or slosh.
"""
from sivb_passivation import SivbPassivation,COMMANDS as PASSIVATION_COMMANDS
from sivb_point_level import SivbPointLevel,COMMANDS as POINT_LEVEL_COMMANDS
from sivb_repressurization import SivbRepressurization,COMMANDS as REPRESS_COMMANDS
from sivb_tank_vents import SivbTankVents,COMMANDS as TANK_VENT_COMMANDS
from sivb_services import SivbServices,COMMANDS as SERVICES_COMMANDS
from sivb_solid_ullage import SolidUllage, COMMANDS as SOLID_COMMANDS
from sic_fuel_pressure import SicFuelPressure, COMMANDS as FUEL_PRESSURE_COMMANDS
import copy
import math
from cm_pyro_power import CmPyroPower
from sic_cutoff_protection import SicCutoffProtection, COMMANDS as SIC_PROTECTION_COMMANDS
from sii_tank_feed import SiiTankFeed,COMMANDS as TANK_FEED_COMMANDS
from sii_feed_isolation import SiiFeedIsolation
from sii_engine_relays import SiiEngineRelays, COMMANDS as SII_RELAY_COMMANDS
from sivb_lox_pressure import SivbLoxPressure, COMMANDS as PRESSURE_COMMANDS
from sivb_engine_relays import SivbEngineRelays, COMMANDS as RELAY_COMMANDS
from sivb_continuous_vent import ContinuousVent, COMMANDS as CVS_COMMANDS
from sivb_start_preparation import SivbStartPreparation, COMMANDS as PREPARATION_COMMANDS, EXTRA_COMMANDS as PREPARATION_EXTRA_COMMANDS
from saturn_mixture import MixtureControl, COMMANDS as MIXTURE_COMMANDS, SIVB_COMMANDS, SIVB_POWER_COMMANDS
from saturn_ullage import SaturnUllage,COMMANDS as ULLAGE_COMMANDS
from saturn_jettison import UllageJettison, COMMANDS as JETTISON_COMMANDS

MASKS = {0o2000000:'SIC', 0o4000000:'SII', 0o10000000:'SIVB', 0o40000000:'IU'}
OUT_BITS = {'SIC':18, 'SII':19, 'SIVB':17}


def positive(value, name, zero=False):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0 or (not zero and value == 0):
        raise ValueError('Invalid ' + name)
    return float(value)


class SaturnPropulsion:
    def __init__(self, configuration):
        if not isinstance(configuration, dict) or set(configuration)-{'stages','payload_kg','ullage','ullage_jettison','start_preparation','continuous_vent','aft_interstage_power','sic_cutoff_protection','solid_ullage'} or not {'stages','payload_kg'}<=set(configuration):
            raise ValueError('Explicit stages and payload_kg required')
        self.sic_protection=SicCutoffProtection(configuration['sic_cutoff_protection']) if 'sic_cutoff_protection' in configuration else None
        self.continuous_vent=ContinuousVent(configuration['continuous_vent']) if 'continuous_vent' in configuration else None
        self.start_preparation=SivbStartPreparation(configuration['start_preparation']) if 'start_preparation' in configuration else None
        self.ullage=SaturnUllage(configuration['ullage']) if 'ullage' in configuration else None
        self.jettison=UllageJettison(configuration['ullage_jettison']) if 'ullage_jettison' in configuration else None
        self.solid=SolidUllage(configuration['solid_ullage']) if 'solid_ullage' in configuration else None
        if self.solid and (not self.jettison or sum(r['fuel_kg'] for r in self.solid.config['rockets'])>=self.jettison.config['mass_kg']):raise ValueError('Solid ullage propellant must be included within jettison package mass')
        self.payload = positive(configuration['payload_kg'], 'payload_kg')
        if not isinstance(configuration['stages'],dict) or set(configuration['stages']) != {'SIC', 'SII', 'SIVB'}:
            raise ValueError('All three stages required')
        self.stages = {}
        keys = {'dry_kg', 'fuel_kg', 'oxidizer_kg', 'mixture_ratio', 'engine_thrust_n',
                'engine_flow_kg_s', 'rise_s', 'fall_s', 'separation_delay_s', 'engine_out_fraction', 'aft_interstage_kg'}
        for name, count in [('SIC', 5), ('SII', 5), ('SIVB', 1)]:
            config = configuration['stages'][name]
            if not isinstance(config, dict) or set(config)-keys-{'engines','nozzle','center_engine_index','mixture_control','ignition_delay_s','level_cutoff','ground_preflow','separation_thrust_fraction','separation_power','engine_power','engine_relays','lox_pressure','fuel_pressure','feed_isolation','tank_feed','services','tank_vents','repressurization','point_level','passivation'} or keys-set(config):
                raise ValueError('Complete explicit stage parameters required: ' + name)
            c = {k:positive(config[k], name + '.' + k, zero=k=='aft_interstage_kg') for k in keys}
            if 'mixture_control' in config and name not in ('SII','SIVB'):
                raise ValueError('Mixture control currently requires an upper-stage engine set')
            c['ignition_delay_s']=positive(config.get('ignition_delay_s',0.),name+'.ignition_delay_s',zero=True)
            if 'level_cutoff' in config:
                level=config['level_cutoff']
                if name=='SIVB':raise ValueError('Level cutoff currently models lower-stage cutoff circuits')
                if not isinstance(level,dict) or set(level)!={'fuel_kg','oxidizer_kg','delay_s','provenance'} or not isinstance(level['provenance'],str) or not level['provenance'].strip():raise ValueError('Explicit level-cutoff thresholds, delay and provenance required')
                c['level_cutoff']=dict(level)
                enabled=False
                for tank in ('fuel','oxidizer'):
                    key=tank+'_kg'
                    if level[key] is not None:
                        threshold=positive(level[key],name+'.level.'+key,zero=True)
                        if threshold>=c[key]:raise ValueError('Level threshold must be below loaded inventory')
                        c['level_cutoff'][key]=threshold;enabled=True
                if not enabled:raise ValueError('At least one level sensor required')
                c['level_cutoff']['delay_s']=positive(level['delay_s'],'level cutoff delay',zero=True)
            if 'ground_preflow' in config:
                flow=config['ground_preflow']
                if name!='SIC' or c['ignition_delay_s']<=0 or not isinstance(flow,dict) or set(flow)!={'fuel_kg','oxidizer_kg','provenance'}:
                    raise ValueError('Ground preflow requires S-IC ignition delay and explicit inventories')
                if not isinstance(flow['provenance'],str) or not flow['provenance'].strip():raise ValueError('Ground preflow provenance required')
                c['ground_preflow']=dict(flow)
                for key in ('fuel_kg','oxidizer_kg'):
                    value=positive(flow[key],'preflow '+key,zero=True)
                    if value>=c[key]:raise ValueError('Ground preflow exhausts loaded inventory')
                    c['ground_preflow'][key]=value
            center=config.get('center_engine_index',0)
            if type(center) is not int or not 0<=center<count:
                raise ValueError('Center engine index outside physical engine array: '+name)
            c['center_engine_index']=center
            if 'nozzle' in config:c['nozzle']=self._nozzle(config['nozzle'])
            if 'engines' in config:
                rows=config['engines']
                if not isinstance(rows,list) or len(rows)!=count:raise ValueError('Explicit physical engine count required: '+name)
                c['engines']=[]
                for row in rows:
                    fields={'engine_thrust_n','engine_flow_kg_s','mixture_ratio','rise_s','fall_s'}
                    if not isinstance(row,dict) or set(row)-fields-{'nozzle'} or fields-set(row):raise ValueError('Complete per-engine propulsion parameters required')
                    e={k:positive(row[k],name+'.engine.'+k) for k in fields}
                    if not all(math.isfinite(v) and v>0 for v in (e['engine_thrust_n']/e['engine_flow_kg_s'],e['engine_flow_kg_s']/(1+e['mixture_ratio']),e['engine_flow_kg_s']*e['mixture_ratio']/(1+e['mixture_ratio']))):raise ValueError('Per-engine derived parameters overflow or underflow')
                    if 'nozzle' in row:e['nozzle']=self._nozzle(row['nozzle'])
                    elif 'nozzle' in c:e['nozzle']=copy.deepcopy(c['nozzle'])
                    c['engines'].append(e)
                if not all(math.isfinite(sum(e[k] for e in c['engines'])) for k in ('engine_thrust_n','engine_flow_kg_s')):raise ValueError('Combined per-engine parameters overflow')
            if name!='SII' and c['aft_interstage_kg']:
                raise ValueError('Only S-II has a separately modeled aft interstage')
            if not 0 < c['engine_out_fraction'] < 1:
                raise ValueError('Engine-out threshold must be between zero and one')
            c['separation_thrust_fraction']=positive(config.get('separation_thrust_fraction',c['engine_out_fraction']),'separation thrust fraction')
            if c['separation_thrust_fraction']>=1:raise ValueError('Separation thrust fraction must be below one')
            derived=[c['fuel_kg']*(1+c['mixture_ratio']), c['oxidizer_kg']*(1+c['mixture_ratio'])/c['mixture_ratio'], c['engine_thrust_n']/c['engine_flow_kg_s'], count*c['engine_flow_kg_s'],count*c['engine_thrust_n']]
            if not all(math.isfinite(x) for x in derived):
                raise ValueError('Stage parameters overflow derived quantities')
            self.stages[name] = dict(config=c, fuel=c['fuel_kg'], oxidizer=c['oxidizer_kg'],
                fractions=[0.] * count, commands=[False] * count, attached=True,
                armed=set(), cutoff_enabled=False, engine_out_sent=False,
                separation_due=None, ignition_due=None, ground_start_epoch=None, preflow_removed_kg=0., level_cutoff_due=None, level_cutoff_fired=False, shutdowns=[], starts=0, burned=0., impulse=0., engine_impulse=[0.]*count)
            if name=='SIVB' and self.start_preparation and self.start_preparation.physical is not None:
                if self.start_preparation.physical['capacity_kg']*self.start_preparation.charge>=c['dry_kg']:raise ValueError('Start-tank gas must fit dry inventory')
                self.stages[name]['start_preparation']=self.start_preparation
            if 'passivation' in config:
                if name!='SIVB':raise ValueError('Passivation is S-IVB only')
                self.stages[name]['passivation']=SivbPassivation(config['passivation'])
            if 'point_level' in config:
                if name!='SIVB':raise ValueError('Point-level interface is S-IVB only')
                point=SivbPointLevel(config['point_level'])
                if any(point.config[n] is not None and point.config[n]>=c[n] for n in ('fuel_kg','oxidizer_kg')):raise ValueError('Point sensors must be below initial liquid inventories')
                self.stages[name]['point_level']=point
            if 'mixture_control' in config:self.stages[name]['mixture']=MixtureControl(config['mixture_control'],name)
            if 'lox_pressure' in config:
                if name!='SIVB' or config['lox_pressure'].get('initial_oxidizer_kg')!=c['oxidizer_kg']:raise ValueError('S-IVB pressure inventory must match loaded LOX')
                pressure=SivbLoxPressure(config['lox_pressure'])
                if pressure.tank+pressure.bottle>=c['dry_kg']:raise ValueError('Pressurant inventory must be included in stage dry mass')
                self.stages[name]['lox_pressure']=pressure
            if 'fuel_pressure' in config:
                if name!='SIC' or config['fuel_pressure'].get('initial_fuel_kg')!=c['fuel_kg']:raise ValueError('S-IC pressure inventory must match fuel load')
                pressure=SicFuelPressure(config['fuel_pressure'])
                if pressure.tank+pressure.bottle>=c['dry_kg']:raise ValueError('Pressurant must be included in dry mass')
                self.stages[name]['fuel_pressure']=pressure
            if 'services' in config:
                if name!='SIVB':raise ValueError('Pneumatic services require S-IVB')
                service=SivbServices(config['services'])
                if service.helium>=c['dry_kg']:raise ValueError('Service helium must fit dry inventory')
                self.stages[name]['services']=service
            if 'tank_vents' in config:
                if name!='SIVB' or 'lox_pressure' not in self.stages[name] or config['tank_vents'].get('initial_fuel_kg')!=c['fuel_kg']:raise ValueError('S-IVB vents require shared LOX pressure and matching fuel inventory')
                vents=SivbTankVents(config['tank_vents']);lp=self.stages[name]['lox_pressure']
                gas=vents.gas+lp.tank+lp.bottle+(self.stages[name]['services'].helium if 'services' in self.stages[name] else 0.)
                if gas>=c['dry_kg']:raise ValueError('Combined vent and service gas must fit dry inventory')
                self.stages[name]['tank_vents']=vents
            if 'repressurization' in config:
                if name!='SIVB' or 'tank_vents' not in self.stages[name]:raise ValueError('Repressurization requires shared S-IVB vent and pressure inventories')
                repress=SivbRepressurization(config['repressurization']);stage=self.stages[name];lp=stage['lox_pressure']
                if repress.config['gas_constant_j_kg_k']!=lp.config['gas_constant_j_kg_k']:raise ValueError('Repressurization and LOX gas species differ')
                total=repress.initial_gas+stage['tank_vents'].gas+lp.tank+lp.bottle+(stage['services'].helium if 'services' in stage else 0.)
                if total>=c['dry_kg']:raise ValueError('Combined repressurization inventories must fit stage dry mass')
                stage['repressurization']=repress
            if 'tank_feed' in config:
                if name!='SII' or config['tank_feed'].get('initial_fuel_kg')!=c['fuel_kg']:raise ValueError('S-II tank/feed must match liquid inventory')
                feed=SiiTankFeed(config['tank_feed'])
                if feed.initial_gas>=c['dry_kg']:raise ValueError('Initial hydrogen gas must be included in stage dry mass')
                self.stages[name]['tank_feed']=feed
            if 'feed_isolation' in config:
                if name!='SII':raise ValueError('Feed isolation is S-II only')
                self.stages[name]['feed_isolation']=SiiFeedIsolation(config['feed_isolation'])
            if 'engine_relays' in config:
                if name not in ('SII','SIVB'):raise ValueError('Upper-stage engine relays require SII or SIVB')
                self.stages[name]['relays']=(SiiEngineRelays if name=='SII' else SivbEngineRelays)(config['engine_relays'])
            if 'engine_power' in config:
                h=config['engine_power']
                if not isinstance(h,dict) or set(h)-{'failed_engines'}!={'powered','failed','provenance'} or any(type(h[k]) is not bool for k in ('powered','failed')) or not isinstance(h['provenance'],str) or not h['provenance'].strip():raise ValueError('Explicit engine supply state and provenance required')
                failed=h.get('failed_engines',[])
                if not isinstance(failed,list) or len(set(failed))!=len(failed) or any(type(i) is not int or not 0<=i<count for i in failed):raise ValueError('Unique known engine power failures required')
                self.stages[name]['engine_power']=copy.deepcopy(h)
        upper=self.stages['SIVB'];gas=0.
        if 'passivation' in upper:gas+=upper['passivation'].helium
        if 'start_preparation' in upper:gas+=self.start_preparation.physical['capacity_kg']*self.start_preparation.charge
        if 'tank_vents' in upper:gas+=upper['tank_vents'].gas
        if 'repressurization' in upper:gas+=upper['repressurization'].initial_gas
        if 'lox_pressure' in upper:gas+=upper['lox_pressure'].tank+upper['lox_pressure'].bottle
        if 'services' in upper:gas+=upper['services'].helium
        if gas>=upper['config']['dry_kg']:raise ValueError('Combined S-IVB gas inventory exceeds dry mass')
        self.separation_power = {}
        for name, stage in configuration['stages'].items():
            if 'separation_power' not in stage:
                continue
            power = stage['separation_power']
            if name == 'SIVB' or not isinstance(power, dict) or set(power) != {'circuits', 'response'}:
                raise ValueError('Separation power requires lower-stage circuits and response')
            # Shared estimated firing-energy law; no CM hardware constants are used.
            self.separation_power[name] = CmPyroPower(power['circuits'], power['response'])
        power=configuration.get('aft_interstage_power')
        if power is not None and (not isinstance(power,dict) or set(power)!={'circuits','response'}):raise ValueError('Explicit aft interstage circuits and response required')
        self.aft_power=CmPyroPower(power['circuits'],power['response']) if power else None
        self.ambient_pressure_pa = None
        self.seconds = 0.
        self.sequence = 0
        self.cycle = -1
        self.fault = None
        self.events = []
        self.inputs = []
        self.released_mass = 0.
        self.interstage_armed = False
        self.interstage_released = False
        self.interstage_due = None
        self.initial_mass = self.mass
        if not math.isfinite(self.initial_mass):raise ValueError('Total vehicle mass overflows')
        self.external_consumed_mass=0.
        self.unmodeled = {}
        self.interstage_armed = False
        self.interstage_released = False

    @staticmethod
    def _nozzle(value):
        if not isinstance(value,dict) or set(value)!={'exit_area_m2','reference_pressure_pa'}:
            raise ValueError('Explicit nozzle exit area and reference pressure required')
        return dict(exit_area_m2=positive(value['exit_area_m2'],'nozzle area'),
                    reference_pressure_pa=positive(value['reference_pressure_pa'],'reference pressure',zero=True))

    @staticmethod
    def _thrust(engine,pressure):
        thrust=engine['engine_thrust_n']
        if 'nozzle' in engine:
            if pressure is None:raise ValueError('Ambient pressure required for configured nozzle')
            n=engine['nozzle']
            thrust+=(n['reference_pressure_pa']-pressure)*n['exit_area_m2']
        return positive(thrust,'pressure-corrected thrust',zero=True)

    @staticmethod
    def dry_mass(stage):
        return stage['config']['dry_kg']-(stage['passivation'].helium_vented if 'passivation' in stage else 0.)+(stage['start_preparation'].retained_gas_delta if 'start_preparation' in stage else 0.)+(stage['tank_vents'].returned_kg-stage['tank_vents'].vented if 'tank_vents' in stage else 0.)-(stage['services'].vented if 'services' in stage else 0.)+(stage['tank_feed'].retained_gas_delta if 'tank_feed' in stage else 0.)

    @property
    def mass(self):
        return self.payload + (self.jettison.mass-(self.solid.burned if self.solid and not self.jettison.released else 0.) if self.jettison else 0.) + (self.ullage.mass if self.ullage else 0.) + sum(self.dry_mass(s)+s['fuel']+s['oxidizer']+(s['config']['aft_interstage_kg'] if not self.interstage_released else 0.)
                                  for s in self.stages.values() if s['attached'])

    def ground_ignite(self):
        if self.stages['SIC']['starts'] or not self.stages['SIC']['attached'] or any(s['starts'] for n,s in self.stages.items() if n!='SIC'):
            raise ValueError('Ground ignition requires an attached, previously unstarted launch stack')
        s=self.stages['SIC'];s['commands']=[True]*5;s['starts']=1
        s['ground_start_epoch']=self.seconds
        if s['config']['ignition_delay_s']:s['ignition_due']=self.seconds+s['config']['ignition_delay_s']

    def _event(self, kind, stage):
        self.events.append(dict(seconds=self.seconds, kind=kind, stage=stage))

    def consume(self, event):
        if self.fault:
            raise ValueError('Plant fault latched: ' + self.fault)
        try:
            if not isinstance(event,dict) or any(type(event.get(k)) is not int for k in ('sequence','cycle','stage_mask','address')):
                raise ValueError('Integer selector event fields required')
            if event['sequence'] != self.sequence+1 or event['cycle'] <= self.cycle:
                raise ValueError('Missing, duplicate or reversed selector event')
            if event['stage_mask'] not in MASKS or not 0 <= event['address'] <= 127:
                raise ValueError('Invalid selector stage/address')
            if abs(event['cycle']*168/2048000-self.seconds) > 1e-8:
                raise ValueError('Plant must advance to the selector event time')
            candidate=copy.deepcopy(self)
            name=MASKS[event['stage_mask']];address=event['address']
            modeled={'SIC':(0o77,0o21,0o23,0o15,0o143,0o156,0o157,0o122),
                     'SII':(0o34,0o7,0o157,0o63,0o104,0o142,0o136,0o77,0o2,0o163,0o42),
                     'SIVB':(0o23,0o115,0o54),'IU':(0o163,)}
            if address not in modeled[name] and not (name=='SIVB' and 'passivation' in self.stages[name] and address in PASSIVATION_COMMANDS) and not (name=='SIVB' and 'point_level' in self.stages[name] and address in POINT_LEVEL_COMMANDS) and not (name=='SIVB' and 'repressurization' in self.stages[name] and address in REPRESS_COMMANDS) and not (name=='SIVB' and 'tank_vents' in self.stages[name] and address in TANK_VENT_COMMANDS) and not (name=='SIVB' and 'services' in self.stages[name] and address in SERVICES_COMMANDS) and not (name=='SII' and 'tank_feed' in self.stages[name] and address in TANK_FEED_COMMANDS) and not (name=='SII' and 'feed_isolation' in self.stages[name] and address in (0o75,0o55,0o122,0o126)) and not (self.sic_protection and (name,address) in SIC_PROTECTION_COMMANDS) and not (name=='SIVB' and self.solid and address in SOLID_COMMANDS) and not (name=='SIC' and 'fuel_pressure' in self.stages[name] and address in FUEL_PRESSURE_COMMANDS) and not (name=='SII' and 'relays' in self.stages[name] and address in SII_RELAY_COMMANDS) and not (name=='SIVB' and 'lox_pressure' in self.stages[name] and address in PRESSURE_COMMANDS) and not (name=='SIVB' and 'relays' in self.stages[name] and address in RELAY_COMMANDS) and not (name=='SIVB' and self.continuous_vent and address in CVS_COMMANDS) and not (name=='SIVB' and self.start_preparation and (address in PREPARATION_COMMANDS or (self.start_preparation.physical is not None and address in PREPARATION_EXTRA_COMMANDS))) and not (name=='SIVB' and 'mixture' in self.stages['SIVB'] and (address in SIVB_COMMANDS or (self.stages['SIVB']['mixture'].pu_power is not None and address in SIVB_POWER_COMMANDS))) and not (name=='SII' and 'mixture' in self.stages['SII'] and address in MIXTURE_COMMANDS) and not (name=='SIVB' and self.ullage and address in ULLAGE_COMMANDS) and not (name=='SIVB' and self.jettison and address in JETTISON_COMMANDS):
                key=f'{name}/{address:03o}'
                candidate.unmodeled[key]=candidate.unmodeled.get(key,0)+1
            candidate._command(name,address)
            candidate.sequence=event['sequence'];candidate.cycle=event['cycle']
        except ValueError as error:
            self.fault=str(error)
            raise
        self.__dict__.update(candidate.__dict__)

    @staticmethod
    def _shutdown(s, reason, indices, seconds, residual=None):
        active=[i for i in indices if s['commands'][i]]
        if active:
            s['shutdowns'].append(dict(seconds=seconds,reason=reason,engines=active,
                                      burn_number=s['starts'],fuel_kg=s['fuel'] if residual is None else max(0.,residual[0]),
                                      oxidizer_kg=s['oxidizer'] if residual is None else max(0.,residual[1])))

    def _stop(self, name, center=False, reason='selector'):
        s=self.stages[name]
        indices=[s['config']['center_engine_index']] if center else range(len(s['commands']))
        self._shutdown(s,reason,indices,self.seconds)
        if 'feed_isolation' in s:s['feed_isolation'].shutdown(indices)
        if center:s['commands'][s['config']['center_engine_index']]=False
        else:s['commands']=[False]*len(s['commands']);s['ignition_due']=None

    def _start(self, name):
        s=self.stages[name]
        lower='SIC' if name=='SII' else 'SII'
        if 'passivation' in s and not s['passivation'].start_allowed:raise ValueError('Active or open passivation path prevents engine start')
        if 'point_level' in s and s['point_level'].tripped:raise ValueError('Latched S-IVB point-level cutoff prevents restart')
        if s['level_cutoff_fired']:raise ValueError('Latched lower-stage level cutoff prevents restart')
        if self.stages[lower]['attached']:
            raise ValueError('Upper stage start before lower stage separation')
        if not s['attached'] or min(s['fuel'],s['oxidizer'])<=0:
            raise ValueError('Start requested on empty or detached stage')
        if not any(s['commands']):
            if name=='SIVB' and 'services' in s:s['services'].start()
            if name=='SIVB' and self.start_preparation:
                spent=self.start_preparation.spent_kg;self.start_preparation.start();self.external_consumed_mass+=self.start_preparation.spent_kg-spent
            s['starts']+=1;self._event('engine_start',name)
            delay=s['config']['ignition_delay_s']
            s['ignition_due']=self.seconds+delay if delay else None
        s['commands']=[True]*len(s['commands'])

    def _separate(self, name, circuit):
        s=self.stages[name]
        if not s['attached']:return  # redundant firing circuit after release
        if circuit not in s['armed']:
            raise ValueError('Unarmed separation command: '+name)
        if any(s['commands']) or max(s['fractions'])>s['config']['separation_thrust_fraction']:
            raise ValueError('Separation commanded before engine shutdown: '+name)
        if name in self.separation_power:
            power = self.separation_power[name]
            power.command(circuit, self.seconds)
            self._schedule_separation_power(name)
            self._event('separation_contact', name)
            return
        if s['separation_due'] is None:
            s['separation_due']=self.seconds+s['config']['separation_delay_s']
            self._event('separation_fired',name)

    def _schedule_separation_power(self, name):
        deadlines = self.separation_power[name].deadlines()
        self.stages[name]['separation_due'] = min(deadlines.values()) if deadlines else None

    def set_separation_power(self, name, circuit, powered):
        """Change an explicitly configured supply at the current plant boundary."""
        if self.fault:
            raise ValueError('Plant fault latched: ' + self.fault)
        if name not in self.separation_power:
            raise ValueError('No configured separation power for this stage')
        if not self.stages[name]['attached']:
            raise ValueError('Released stage firing supply is disconnected')
        self.separation_power[name].set_power(circuit, powered, self.seconds)
        self._schedule_separation_power(name)

    def _command(self,name,address):
        if self.sic_protection:self.sic_protection.command(name,address,self.seconds)
        if name=='SIC' and 'fuel_pressure' in self.stages[name]:self.stages[name]['fuel_pressure'].command(address,self.seconds)
        if name=='SIC':
            s=self.stages[name]
            if address in (0o77,0o21):self._stop(name,center=True)
            elif address in (0o23,0o15):s['cutoff_enabled']=True
            elif address==0o143:s['armed'].add(1)
            elif address==0o156:s['armed'].add(2)
            elif address==0o157:self._separate(name,1)
            elif address==0o122:self._separate(name,2)
        elif name=='SII':
            s=self.stages[name]
            if 'tank_feed' in s:s['tank_feed'].command(address,self.seconds)
            if 'feed_isolation' in s:s['feed_isolation'].command(address,self.seconds)
            if 'relays' in s:s['relays'].command(address,self.seconds)
            if 'mixture' in s and address in MIXTURE_COMMANDS:s['mixture'].command(address,self.seconds)
            elif address in (0o34,0o7):self._start(name)
            elif address==0o157:self._stop(name,center=True)
            elif address in (0o63,0o104):
                if 'relays' not in s or s['relays'].actual('cutoff1' if address==0o63 else 'cutoff2'):self._stop(name)
            elif address in (0o142,0o136):s['cutoff_enabled']=True
            elif address==0o77:s['armed'].add(1)
            elif address==0o2:self._separate(name,1)
            elif address==0o163:self.interstage_armed=True
            elif address==0o42:
                if not self.interstage_armed:raise ValueError('Unarmed aft-interstage command')
                if not self.interstage_released and self.interstage_due is None:
                    if self.stages['SIC']['attached']:raise ValueError('Aft interstage still connected to S-IC')
                    if self.aft_power:
                        # Estimated redundant parallel igniters driven by the original fire contact.
                        for circuit in (1,2):self.aft_power.command(circuit,self.seconds)
                        self.interstage_due=min(self.aft_power.deadlines().values(),default=None)
                    else:self.interstage_due=self.seconds+s['config']['separation_delay_s']
                    self._event('aft_interstage_command',name)
        elif name=='SIVB':
            if 'passivation' in self.stages[name]:self.stages[name]['passivation'].command(address,self.seconds)
            if 'point_level' in self.stages[name]:self.stages[name]['point_level'].command(address,self.seconds)
            if 'repressurization' in self.stages[name]:self.stages[name]['repressurization'].command(address,self.seconds)
            if 'tank_vents' in self.stages[name]:self.stages[name]['tank_vents'].command(address,self.seconds)
            if 'services' in self.stages[name]:self.stages[name]['services'].command(address,self.seconds)
            if self.solid:self.solid.command(address,self.seconds)
            if 'lox_pressure' in self.stages[name]:self.stages[name]['lox_pressure'].command(address,self.seconds)
            if 'relays' in self.stages[name]:self.stages[name]['relays'].command(address,self.seconds)
            if self.continuous_vent and address in CVS_COMMANDS:
                if not self.stages['SIVB']['attached']:raise ValueError('CVS command on detached stage')
                self.continuous_vent.command(address,self.seconds)
            elif 'mixture' in self.stages['SIVB'] and (address in SIVB_COMMANDS or (self.stages['SIVB']['mixture'].pu_power is not None and address in SIVB_POWER_COMMANDS)):
                self.stages['SIVB']['mixture'].command(address,self.seconds)
            elif self.start_preparation and (address in PREPARATION_COMMANDS or (self.start_preparation.physical is not None and address in PREPARATION_EXTRA_COMMANDS)):
                self.start_preparation.command(address,self.seconds)
                if address==0o26 and any(self.stages['SIVB']['commands']):
                    self._stop('SIVB',reason='prevalve');self._event('prevalve_shutdown','SIVB')
            elif self.jettison and address in JETTISON_COMMANDS:
                self.jettison.command(address)
            elif self.ullage and address in ULLAGE_COMMANDS:
                if not self.stages['SIVB']['attached']:raise ValueError('Ullage command on detached stage')
                self.ullage.command(address);self._event('ullage_'+('on' if ULLAGE_COMMANDS[address][1] else 'off')+'_'+str(ULLAGE_COMMANDS[address][0]+1),name)
            elif address==0o23:self._start(name)
            elif address in (0o115,0o54):
                relays=self.stages[name].get('relays')
                contact='cutoff1' if address==0o115 else 'cutoff2'
                if relays is None or relays.actual(contact):self._stop(name)
        elif name=='IU' and address==0o163:
            self.stages['SIVB']['cutoff_enabled']=True
        # Other selector functions have no propulsion effect in this component
        # model. They remain in the original command trace, not claimed modeled.

    def set_aft_interstage_power(self,circuit,powered):
        if self.fault or self.interstage_released or not self.aft_power:raise ValueError('No attached healthy aft-interstage power interface')
        self.aft_power.set_power(circuit,powered,self.seconds)
        self.interstage_due=min(self.aft_power.deadlines().values(),default=None)

    @staticmethod
    def _response(fraction, command, duration, rise, fall):
        target=float(command);tau=rise if command else fall
        decay=math.exp(-duration/tau)
        return target+(fraction-target)*decay, target*duration+(fraction-target)*tau*(-math.expm1(-duration/tau))

    def advance(self, seconds, ambient_pressure_pa=None, longitudinal_specific_acceleration_m_s2=None):
        seconds=positive(seconds,'time',zero=True)
        if self.fault:raise ValueError('Plant fault latched: '+self.fault)
        if seconds < self.seconds-1e-10 or seconds-self.seconds > .02000001:
            raise ValueError('Monotone plant slices of at most 20 ms required')
        if self.start_preparation:
            a=longitudinal_specific_acceleration_m_s2
            if type(a) not in (int,float) or not math.isfinite(a):raise ValueError('Configured start preparation requires measured longitudinal specific acceleration')
        if ambient_pressure_pa is not None:ambient_pressure_pa=positive(ambient_pressure_pa,'ambient pressure',zero=True)
        for stage in self.stages.values():
            if stage['attached']:
                for engine in stage['config'].get('engines',[stage['config']]):self._thrust(engine,ambient_pressure_pa)
        self.ambient_pressure_pa=ambient_pressure_pa
        pending=[s['separation_due'] for s in self.stages.values() if s['attached'] and s['separation_due'] is not None]
        pending.extend(s['ignition_due'] for s in self.stages.values() if s['attached'] and s['ignition_due'] is not None)
        pending.extend(s['point_level'].due for s in self.stages.values() if s['attached'] and 'point_level' in s and s['point_level'].due is not None)
        pending.extend(s['level_cutoff_due'] for s in self.stages.values() if s['attached'] and s['level_cutoff_due'] is not None)
        if self.interstage_due is not None:pending.append(self.interstage_due)
        if self.jettison:
            transition=self.jettison.next_transition()
            if transition is not None:pending.append(transition)
        inside=[t for t in pending if self.seconds<t<seconds]
        if inside:
            self.advance(min(inside),ambient_pressure_pa,longitudinal_specific_acceleration_m_s2);self.advance(seconds,ambient_pressure_pa,longitudinal_specific_acceleration_m_s2);return
        dt=max(0.,seconds-self.seconds)
        for name, power in self.separation_power.items():
            if self.stages[name]['attached']:
                power.advance(seconds)
        if self.aft_power and not self.interstage_released:self.aft_power.advance(seconds)
        if self.start_preparation:
            transfer=self.start_preparation.advance(seconds,longitudinal_specific_acceleration_m_s2,self.stages['SIVB']['fuel'])
            self.stages['SIVB']['fuel']-=transfer['fuel_to_gas_kg'];self.external_consumed_mass+=transfer['vented_kg']
        for name,s in self.stages.items():
            if not s['attached']:continue
            c=s['config']
            if 'ground_preflow' in c and s['ground_start_epoch'] is not None:
                delay=c['ignition_delay_s'];epoch=s['ground_start_epoch']
                fraction=max(0.,min(seconds-epoch,delay)-max(0.,min(self.seconds-epoch,delay)))/delay
                removed=0.
                for tank in ('fuel','oxidizer'):
                    draw=fraction*c['ground_preflow'][tank+'_kg']
                    if draw>s[tank]:raise ValueError('Ground preflow exhausted '+tank)
                    s[tank]-=draw;removed+=draw
                # Explicit estimate: symmetric pre-ignition expulsion has no
                # net thrust; its mass leaves the vehicle, not a hidden sink.
                s['burned']+=removed;s['preflow_removed_kg']+=removed
            if 'tank_feed' in s:
                transfer=s['tank_feed'].advance(seconds,s['fuel'],s['fractions']);s['fuel']-=transfer['fuel_to_gas_kg'];self.external_consumed_mass+=transfer['vented_kg']
            if 'fuel_pressure' in s:s['fuel_pressure'].advance(seconds,s['fuel'])
            if 'services' in s:self.external_consumed_mass+=s['services'].advance(seconds,s['fractions'][0])
            if 'lox_pressure' in s:s['lox_pressure'].advance(seconds,s['oxidizer'],s['services'].temperature if 'services' in s else None)
            if 'repressurization' in s:
                used=s['repressurization'].advance(seconds,s['fuel'],s['oxidizer'],s['tank_vents'],s['lox_pressure'])
                s['fuel']-=used['fuel_kg'];s['oxidizer']-=used['oxidizer_kg'];self.external_consumed_mass+=used['fuel_kg']+used['oxidizer_kg']
            if 'tank_vents' in s:self.external_consumed_mass+=s['tank_vents'].advance(seconds,s['fuel'],s['lox_pressure'],ambient_pressure_pa)
            if 'passivation' in s:
                used=s['passivation'].advance(seconds,s['fuel'],s['oxidizer'],s['fractions'][0])
                s['fuel']-=used['fuel_kg'];s['oxidizer']-=used['oxidizer_kg'];self.external_consumed_mass+=used['fuel_kg']+used['oxidizer_kg']+used['helium_kg']
            if 'feed_isolation' in s:
                feed=s['feed_isolation'];trips=feed.advance(seconds,s['fractions'],s['commands'])
                if trips:
                    self._shutdown(s,'start_limiter',trips,seconds)
                    for i in trips:s['commands'][i]=False
                    feed.shutdown(trips)
            drives=s['commands'] if s['ignition_due'] is None else [False]*len(s['commands'])
            if 'lox_pressure' in s and not s['lox_pressure'].feed_available:drives=[False]*len(drives)
            if 'tank_vents' in s and not s['tank_vents'].feed_available:drives=[False]*len(drives)
            if 'fuel_pressure' in s and not s['fuel_pressure'].feed_available:drives=[False]*len(drives)
            if 'relays' in s and not s['relays'].drive:drives=[False]*len(drives)
            if 'tank_feed' in s:drives=[d and s['tank_feed'].feed_available(i) for i,d in enumerate(drives)]
            if 'feed_isolation' in s:drives=[d and s['feed_isolation'].feed_available(i) for i,d in enumerate(drives)]
            supply=s.get('engine_power')
            if supply:
                drives=[drive and supply['powered'] and not supply['failed'] and i not in supply.get('failed_engines',[]) for i,drive in enumerate(drives)]
            if name=='SIVB' and self.start_preparation and not self.start_preparation.actual('prevalves_open'):drives=[False]*len(drives)
            if 'mixture' in s:
                point=s['mixture'].advance(seconds,powered=name!='SIVB' or any(s['commands']))
                c=dict(c,**point)
                if 'engines' in c:
                    high=s['mixture'].config['high']
                    c['engines']=[dict(e,engine_thrust_n=e['engine_thrust_n']*point['engine_thrust_n']/high['engine_thrust_n'],engine_flow_kg_s=e['engine_flow_kg_s']*point['engine_flow_kg_s']/high['engine_flow_kg_s'],mixture_ratio=point['mixture_ratio']) for e in c['engines']]
            if 'engines' in c:
                start_fuel=s['fuel']
                self._individual_burn(s,dt,c["engines"],drives)
                if 'tank_vents' in s and 'engine_return' in s['tank_vents'].config:
                    nominal=sum(e['engine_flow_kg_s']/(1+e['mixture_ratio']) for e in c['engines'])
                    s['fuel']-=s['tank_vents'].engine_return((start_fuel-s['fuel'])/nominal,s['fuel'])
                continue
            ratio=c['mixture_ratio']
            usable=min(s['fuel']*(1+ratio),s['oxidizer']*(1+ratio)/ratio)
            def response(t):
                return [self._response(x,u,t,c['rise_s'],c['fall_s']) for x,u in zip(s['fractions'],drives)]
            values=response(dt);required=sum(v[1] for v in values)*c['engine_flow_kg_s']
            burn_time=dt
            if required>usable:
                lo,hi=0.,dt
                for _ in range(45):
                    mid=(lo+hi)/2
                    if sum(v[1] for v in response(mid))*c['engine_flow_kg_s'] < usable:lo=mid
                    else:hi=mid
                burn_time=(lo+hi)/2;values=response(burn_time);required=usable
                self._shutdown(s,'propellant_exhaustion',range(len(s['commands'])),self.seconds+burn_time,(s['fuel']-required/(1+ratio),s['oxidizer']-required*ratio/(1+ratio)))
                s['commands']=[False]*len(s['commands'])
                # No propellant implies no chamber thrust; remaining pressure
                # decay/line inventory requires a more detailed engine model.
                s['fractions']=[0.]*len(s['fractions'])
            else:s['fractions']=[v[0] for v in values]
            s['fuel']=max(0.,s['fuel']-required/(1+ratio))
            s['oxidizer']=max(0.,s['oxidizer']-required*ratio/(1+ratio))
            if 'tank_vents' in s and 'engine_return' in s['tank_vents'].config:
                s['fuel']-=s['tank_vents'].engine_return(required/c['engine_flow_kg_s'],s['fuel'])
            impulse=required*self._thrust(c,ambient_pressure_pa)/c['engine_flow_kg_s']
            total_response=sum(v[1] for v in values)
            if total_response>0:
                for i,value in enumerate(values):s['engine_impulse'][i]+=impulse*value[1]/total_response
            s['burned']+=required;s['impulse']+=impulse
        if self.sic_protection and self.stages['SIC']['attached'] and self.stages['SIC']['starts']:
            stage=self.stages['SIC']
            for i in self.sic_protection.evaluate(seconds,stage['fractions'],stage['config']['engine_out_fraction']):stage['commands'][i]=False
        if self.continuous_vent:
            stage=self.stages['SIVB']
            vented=self.continuous_vent.advance(seconds,stage['fuel'] if stage['attached'] else 0.)
            stage['fuel']-=vented;stage['burned']+=vented
        if self.solid:self.solid.advance(seconds,not self.jettison.released)
        if self.ullage:self.ullage.advance(dt)
        self.seconds=seconds
        if self.jettison:
            released=self.jettison.released
            self.jettison.advance(seconds)
            if self.jettison.released and not released:
                if self.solid and self.solid.active:raise ValueError('Powered released ullage rocket propagation unsupported')
                self.released_mass+=self.jettison.config['mass_kg']-(self.solid.burned if self.solid else 0.)
                self._event('ullage_package_released','SIVB')
        if self.interstage_due is not None and seconds>=self.interstage_due:
            self.released_mass+=self.stages['SII']['config']['aft_interstage_kg']
            self.interstage_released=True;self.interstage_due=None
            self._event('aft_interstage_released','SII')
        for name,s in self.stages.items():
            if not s['attached']:continue
            if 'point_level' in s:
                tripped=s['point_level'].tripped
                if s['point_level'].advance(seconds,s['fuel'],s['oxidizer'],s['cutoff_enabled'] and bool(s['starts'])) and not tripped:
                    self._stop(name,reason='point_level_sensor');self._event('point_level_cutoff',name)
            level=s['config'].get('level_cutoff')
            if level and s['cutoff_enabled'] and s['starts'] and not s['level_cutoff_fired']:
                low=any(level[k+'_kg'] is not None and s[k]<=level[k+'_kg'] for k in ('fuel','oxidizer'))
                if low and s['level_cutoff_due'] is None:
                    s['level_cutoff_due']=seconds+level['delay_s'];self._event('low_propellant_detected',name)
                if s['level_cutoff_due'] is not None and seconds>=s['level_cutoff_due']:
                    self._stop(name,reason='level_sensor');s['level_cutoff_due']=None;s['level_cutoff_fired']=True
                    self._event('level_cutoff',name)
            if s['ignition_due'] is not None and seconds>=s['ignition_due']:
                s['ignition_due']=None;self._event('ignition_valve_open',name)
            # A held chamber-pressure indication falls only after thrust has
            # actually recovered, not when an ignition command is issued.
            if s['engine_out_sent'] and max(s['fractions'])>s['config']['engine_out_fraction']:
                s['engine_out_sent']=False
                self.inputs.append(dict(seconds=self.seconds,port=0o137,bit=OUT_BITS[name],level=0))
                self._event('engine_out_cleared',name)
            supply=s.get('engine_power')
            feed_lost=name=='SIVB' and self.start_preparation is not None and not self.start_preparation.actual('prevalves_open')
            drive_lost=('tank_vents' in s and not s['tank_vents'].feed_available) or ('fuel_pressure' in s and not s['fuel_pressure'].feed_available) or ('lox_pressure' in s and not s['lox_pressure'].feed_available) or ('relays' in s and not s['relays'].drive) or not any(s['commands']) or bool(supply and (not supply['powered'] or supply['failed'])) or feed_lost
            if s['starts'] and s['cutoff_enabled'] and drive_lost and max(s['fractions'])<=s['config']['engine_out_fraction'] and not s['engine_out_sent']:
                s['engine_out_sent']=True
                self.inputs.append(dict(seconds=self.seconds,port=0o137,bit=OUT_BITS[name],level=1))
                self._event('engine_out',name)
            if s['separation_due'] is not None and seconds+1e-10>=s['separation_due']:
                s['attached']=False
                self.released_mass+=self.dry_mass(s)+s['fuel']+s['oxidizer']+(s['config']['aft_interstage_kg'] if not self.interstage_released else 0.)
                if name=='SII':self.interstage_released=True;self.interstage_due=None
                self._event('separated',name)
        if not math.isclose(self.mass+self.released_mass+self.external_consumed_mass+sum(s['burned'] for s in self.stages.values())+(self.ullage.burned if self.ullage else 0.)+(self.solid.burned if self.solid else 0.),self.initial_mass,rel_tol=1e-10,abs_tol=1e-8):
            self.fault='Mass conservation failure';raise ValueError(self.fault)

    def _individual_burn(self,s,dt,engines=None,commands=None):
        """Different engine flows/mixtures share two tanks and one depletion time.

        Each response is integrated analytically. If either tank empties, solve
        for that instant, retain the other tank's residual, and stop all engines.
        Residual-level sensors, line inventory and chamber-pressure dynamics are
        separate requirements; this is physical exhaustion, not a sensor model.
        """
        engines=s['config']['engines'] if engines is None else engines
        commands=s['commands'] if commands is None else commands
        def response(t):
            values=[self._response(x,u,t,e['rise_s'],e['fall_s']) for x,u,e in zip(s['fractions'],commands,engines)]
            flows=[v[1]*e['engine_flow_kg_s'] for v,e in zip(values,engines)]
            fuel=sum(m/(1+e['mixture_ratio']) for m,e in zip(flows,engines))
            oxidizer=sum(m*e['mixture_ratio']/(1+e['mixture_ratio']) for m,e in zip(flows,engines))
            return values,fuel,oxidizer
        values,fuel,oxidizer=response(dt)
        if fuel>s['fuel'] or oxidizer>s['oxidizer']:
            lo,hi=0.,dt
            for _ in range(52):
                mid=(lo+hi)/2;_,f,o=response(mid)
                if f<=s['fuel'] and o<=s['oxidizer']:lo=mid
                else:hi=mid
            values,fuel,oxidizer=response(lo)
            # The lower bracket avoids an overdraw. Set the limiting tank
            # exactly empty so roundoff cannot authorize a restart.
            _,upper_fuel,upper_oxidizer=response(hi)
            if upper_fuel>s['fuel']:fuel=s['fuel']
            if upper_oxidizer>s['oxidizer']:oxidizer=s['oxidizer']
            self._shutdown(s,'propellant_exhaustion',range(len(s['commands'])),self.seconds+(lo+hi)/2,(s['fuel']-fuel,s['oxidizer']-oxidizer))
            s['commands']=[False]*len(engines);s['fractions']=[0.]*len(engines)
        else:s['fractions']=[v[0] for v in values]
        s['fuel']=max(0.,s['fuel']-fuel);s['oxidizer']=max(0.,s['oxidizer']-oxidizer)
        impulses=[v[1]*self._thrust(e,self.ambient_pressure_pa) for v,e in zip(values,engines)]
        for i,value in enumerate(impulses):s['engine_impulse'][i]+=value
        s['burned']+=fuel+oxidizer;s['impulse']+=sum(impulses)

    def drain_inputs(self):
        values=self.inputs;self.inputs=[];return values

    def snapshot(self):
        return dict(seconds=self.seconds,ambient_pressure_pa=self.ambient_pressure_pa,mass_kg=self.mass,released_mass_kg=self.released_mass,
            consumed_mass_kg=self.external_consumed_mass+sum(s['burned'] for s in self.stages.values())+(self.ullage.burned if self.ullage else 0.)+(self.solid.burned if self.solid else 0.),
            impulse_ns=sum(s['impulse']+(s['passivation'].impulse if 'passivation' in s else 0.) for s in self.stages.values())+(self.ullage.impulse if self.ullage else 0.)+(self.continuous_vent.impulse if self.continuous_vent else 0.),
            ullage=self.ullage.snapshot() if self.ullage else None,
            **({'solid_ullage':self.solid.snapshot()} if self.solid else {}),
            ullage_jettison=self.jettison.snapshot() if self.jettison else None,
            start_preparation=self.start_preparation.snapshot() if self.start_preparation else None,
            **({'continuous_vent':self.continuous_vent.snapshot()} if self.continuous_vent else {}),
            **({'engine_power':{n:copy.deepcopy(s['engine_power']) for n,s in self.stages.items() if 'engine_power' in s}} if any('engine_power' in s for s in self.stages.values()) else {}),
            **({'aft_interstage_power':self.aft_power.snapshot()} if self.aft_power else {}),
            **({'separation_power':{n:p.snapshot() for n,p in self.separation_power.items()}} if self.separation_power else {}),
            **({'passivation':{n:s['passivation'].snapshot() for n,s in self.stages.items() if 'passivation' in s}} if any('passivation' in s for s in self.stages.values()) else {}),
            **({'point_level':{n:s['point_level'].snapshot() for n,s in self.stages.items() if 'point_level' in s}} if any('point_level' in s for s in self.stages.values()) else {}),
            **({'repressurization':{n:s['repressurization'].snapshot() for n,s in self.stages.items() if 'repressurization' in s}} if any('repressurization' in s for s in self.stages.values()) else {}),
            **({'tank_vents':{n:s['tank_vents'].snapshot() for n,s in self.stages.items() if 'tank_vents' in s}} if any('tank_vents' in s for s in self.stages.values()) else {}),
            **({'services':{n:s['services'].snapshot() for n,s in self.stages.items() if 'services' in s}} if any('services' in s for s in self.stages.values()) else {}),
            **({'tank_feed':{n:s['tank_feed'].snapshot() for n,s in self.stages.items() if 'tank_feed' in s}} if any('tank_feed' in s for s in self.stages.values()) else {}),
            **({'feed_isolation':{n:s['feed_isolation'].snapshot() for n,s in self.stages.items() if 'feed_isolation' in s}} if any('feed_isolation' in s for s in self.stages.values()) else {}),
            **({'engine_relays':{n:s['relays'].snapshot() for n,s in self.stages.items() if 'relays' in s}} if any('relays' in s for s in self.stages.values()) else {}),
            **({'lox_pressure':{n:s['lox_pressure'].snapshot() for n,s in self.stages.items() if 'lox_pressure' in s}} if any('lox_pressure' in s for s in self.stages.values()) else {}),
            **({'sic_cutoff_protection':self.sic_protection.snapshot()} if self.sic_protection else {}),
            mixture_controls={n:s['mixture'].snapshot() for n,s in self.stages.items() if 'mixture' in s},
            **({'fuel_pressure':{n:s['fuel_pressure'].snapshot() for n,s in self.stages.items() if 'fuel_pressure' in s}} if any('fuel_pressure' in s for s in self.stages.values()) else {}),
            stages={n:{k:v for k,v in s.items() if k not in ('armed','config','mixture','relays','lox_pressure','fuel_pressure','feed_isolation','tank_feed','services','tank_vents','repressurization','start_preparation','point_level','passivation')} for n,s in copy.deepcopy(self.stages).items()},
            events=copy.deepcopy(self.events),selector_sequence=self.sequence,fault=self.fault,
            aft_interstage_released=self.interstage_released,
            unmodeled_selector_functions=dict(self.unmodeled),
            flight_calibration_verified=False,trajectory_modeled=False)


def bench_configuration():
    stages={}
    for name,fuel in [('SIC',300.),('SII',600.),('SIVB',100.)]:
        stages[name]=dict(dry_kg=100.,fuel_kg=fuel,oxidizer_kg=2*fuel,mixture_ratio=2.,
            engine_thrust_n=1000.,engine_flow_kg_s=1. if name!='SIVB' else 2.,
            rise_s=.1,fall_s=.1,separation_delay_s=.02,engine_out_fraction=.01,aft_interstage_kg=20. if name=='SII' else 0.)
    return dict(payload_kg=100.,stages=stages)
