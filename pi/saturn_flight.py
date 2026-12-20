"""Coupled three-stage Saturn mechanics with explicitly supplied parameters.

One state owns propulsion, FCC/gimbals, moving mass geometry, translation,
rotation and released rigid bodies. This is not calibrated AS-512 flight:
optional spherical drag is explicitly configured; structural/slosh modes,
full APS and physical ST-124 remain separate.
"""
from saturn_downlink import SaturnDownlink
from saturn_stage_downlinks import StageDownlinks
from saturn_escape import SaturnEscape
from physical_state_copy import clone as state_clone
from cm_saturn_panel import CmSaturnPanel
from cm_saturn_control import CmSaturnControl
from iu_command_receiver import IuCommandReceiver,RESET_PORTS,reset_strobe
from iu_restart_alert import IuRestartAlert
from saturn_fcc_power import FccPower
from sii_control_routing import SiiControlRouting
from saturn_qball import QBall
from saturn_eds_rates import EdsRates
from sii_pogo import SiiPogo
from saturn_telemetry_calibration import TelemetryCalibration
from iu_cooling import IuCooling
from saturn_spacecraft_indications import SpacecraftIndications
from sivb_hydraulics import SivbHydraulics
from sii_hydraulics import SiiHydraulics
from sic_engine_cant import SicEngineCant
from cm_pyro_power import CmPyroPower
import copy,math
from saturn_propulsion import SaturnPropulsion,positive
from saturn_jettison import NAME as JETTISON_NAME
from saturn_fcc import FlightControlComputer,RateLimitedActuator
from saturn_fcc_selectors import FccSelectors
from saturn_stage_control import engine_wrench
from lvda_attitude_commands import AttitudeCommands,decode,PORTS,CONTROL_PORTS
from gravity_field import GravityField
from reference_surface import ReferenceSurface
from saturn_atmosphere import SaturnAtmosphere
from saturn_pad import SaturnPad
from saturn_aps import SaturnApsControl
from reference_frames import vector,rotate,quaternion,inverse
from rigid_body import RigidBody,physical_inertia,tensor,parallel_axis,cross,mv,separate
from staging import ReleasedStage

STAGES=('SIC','SII','SIVB')
PARTS={'payload','SII_AFT'}|{n+'_'+p for n in STAGES for p in ('dry','fuel','oxidizer')}


class SaturnFlight:
    def __init__(self,config):
        keys={'propulsion','geometry','fcc','selector_banks','engines','initial_ladder_words',
              'position_m','velocity_m_s','body_to_inertial','body_rate_rad_s',
              'mu_m3_s2','radius_m','gravity','releases','provenance'}
        if not isinstance(config,dict) or set(config)-keys-{'ullage_mounts','atmosphere','pad','surface','aps_control','tower','sic_cant','sii_hydraulics','sii_pogo','sivb_hydraulics','spacecraft_indications','iu_cooling','telemetry_calibration','eds_rates','qball','sii_control_routing','cm_control','cm_panel','telemetry_downlink','stage_downlinks','escape','fcc_power','restart_alert','command_receiver','selector_hardware'} or keys-set(config):raise ValueError('Complete integrated Saturn configuration required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Vehicle parameter provenance required')
        self.selector_delivery={}
        self.config=copy.deepcopy(config);self.propulsion=SaturnPropulsion(config['propulsion'])
        self.cm_control=CmSaturnControl(config['cm_control']) if 'cm_control' in config else None
        self.cm_panel=CmSaturnPanel(config['cm_panel']) if 'cm_panel' in config else None
        if self.cm_panel and not {'spacecraft_indications','eds_rates'}<=set(config):raise ValueError('CM panel requires connected Saturn indication and rate sources')
        self.command_receiver=IuCommandReceiver(config['command_receiver']) if 'command_receiver' in config else None
        self.restart_alert=IuRestartAlert(config['restart_alert']) if 'restart_alert' in config else None
        self.fcc_power=FccPower(config['fcc_power']) if 'fcc_power' in config else None
        self.sii_control_routing=SiiControlRouting(config['sii_control_routing']) if 'sii_control_routing' in config else None
        self.sii_pogo=SiiPogo(config['sii_pogo']) if 'sii_pogo' in config else None
        if self.sii_pogo and self.sii_pogo.gas+self.sii_pogo.bottle>=self.propulsion.stages['SII']['config']['dry_kg']:raise ValueError('POGO gas must be included in stage dry inventory')
        self.qball=QBall(config['qball']) if 'qball' in config else None
        if self.qball and ('atmosphere' not in config or self.qball.config['attachment']=='tower' and 'tower' not in config):raise ValueError('Q-ball needs a physical atmosphere and its configured attachment')
        self.eds_rates=EdsRates(config['eds_rates']) if 'eds_rates' in config else None
        self.stage_downlinks=StageDownlinks(config['stage_downlinks']) if 'stage_downlinks' in config else None
        self.telemetry_downlink=SaturnDownlink(config['telemetry_downlink']) if 'telemetry_downlink' in config else None
        if self.telemetry_downlink and 'telemetry_calibration' not in config:raise ValueError('Downlink requires physical telemetry source')
        self.telemetry_calibration=TelemetryCalibration(config['telemetry_calibration']) if 'telemetry_calibration' in config else None
        self.iu_cooling=IuCooling(config['iu_cooling']) if 'iu_cooling' in config else None
        if self.iu_cooling and self.iu_cooling.water>=self.propulsion.payload:raise ValueError('IU cooling water must be included in payload inventory')
        self.spacecraft_indications=SpacecraftIndications(config['spacecraft_indications']) if 'spacecraft_indications' in config else None
        self.sivb_hydraulics=SivbHydraulics(config['sivb_hydraulics']) if 'sivb_hydraulics' in config else None
        self.sii_hydraulics=SiiHydraulics(config['sii_hydraulics']) if 'sii_hydraulics' in config else None
        self.sic_cant=SicEngineCant(config['sic_cant']) if 'sic_cant' in config else None
        self.escape=SaturnEscape(config['escape']) if 'escape' in config else None
        if self.escape and ('tower' not in config or not self.eds_rates):raise ValueError('Escape requires physical tower and EDS rate distributor')
        if self.escape and (self.escape.canard or self.escape.recovery) and 'atmosphere' not in config:raise ValueError('Escape canard requires configured atmosphere')
        self.tower=None;self.tower_power=None
        if 'tower' in config:
            t=config['tower'];fields={'mass_kg','release_delay_s','automatic_crew_after_aft_release_s','provenance'}
            if not isinstance(t,dict) or set(t)-fields-{'firing_power'} or fields-set(t) or not isinstance(t['provenance'],str) or not t['provenance'].strip():raise ValueError('Explicit tower mass, release delay and crew policy required')
            positive(t['mass_kg'],'tower mass');positive(t['release_delay_s'],'tower release delay')
            if t['mass_kg']>=self.propulsion.payload:raise ValueError('Tower must be part of the loaded payload')
            if t['automatic_crew_after_aft_release_s'] is not None:positive(t['automatic_crew_after_aft_release_s'],'tower crew response delay')
            if 'firing_power' in t:
                power=t['firing_power']
                if not isinstance(power,dict) or set(power)!={'circuits','response'}:raise ValueError('Explicit tower firing power required')
                self.tower_power=CmPyroPower(power['circuits'],power['response'])
            self.tower=dict(configuration=copy.deepcopy(t),released=False,crew_due=None,release_due=None,requests=[])
        if self.escape and (self.escape.config['cm_mass_kg']+self.tower['configuration']['mass_kg']>=self.propulsion.payload or self.escape.fuel+(self.escape.pitch.config['fuel_kg'] if self.escape.pitch else 0.)+(self.escape.jettison.motor.config['fuel_kg'] if self.escape.jettison else 0.)>=self.tower['configuration']['mass_kg']):raise ValueError('Escape CM and motor must fit loaded payload and tower inventories')
        self.aps=SaturnApsControl(config['aps_control'],self.propulsion.ullage) if 'aps_control' in config else None
        if not self.aps and self.propulsion.ullage and any('attitude' in e for e in self.propulsion.ullage.engines):raise ValueError('Attitude engines require APS control and mounts')
        parts=PARTS|({'SIVB_APS1','SIVB_APS2'} if self.propulsion.ullage else set())|({JETTISON_NAME} if self.propulsion.jettison else set())|({'TOWER'} if self.tower else set())|({'CM_ESCAPE'} if self.escape else set())
        if self.iu_cooling and self.iu_cooling.water>=self.propulsion.payload-(self.tower['configuration']['mass_kg'] if self.tower else 0.):raise ValueError('Cooling water and tower must fit retained payload inventory')
        if not isinstance(config['geometry'],dict) or set(config['geometry'])!=parts:raise ValueError('Every dry/propellant/interstage/payload component requires geometry')
        self.geometry={}
        for name,c in config['geometry'].items():
            if not isinstance(c,dict) or set(c)!={'center_body_m','inertia_per_kg_m2'}:raise ValueError('Component center and specific inertia required')
            physical_inertia(c['inertia_per_kg_m2'],allow_zero=True)
            self.geometry[name]=dict(center=vector(c['center_body_m'],3,'Component center'),specific=copy.deepcopy(c['inertia_per_kg_m2']))
        self.ullage_mounts=[]
        if self.propulsion.ullage:
            mounts=config.get('ullage_mounts')
            if not isinstance(mounts,list) or len(mounts)!=2:raise ValueError('Two ullage mounts required')
            for mount in mounts:
                if not isinstance(mount,dict) or set(mount)!={'location_body_m','direction_body'}:raise ValueError('Explicit ullage location and direction required')
                direction=vector(mount['direction_body'],3,'Ullage direction')
                if abs(math.hypot(*direction)-1)>1e-12:raise ValueError('Unit ullage thrust direction required')
                self.ullage_mounts.append(dict(location=vector(mount['location_body_m'],3,'Ullage location'),direction=direction))
        elif 'ullage_mounts' in config:raise ValueError('Ullage mounts without propulsion modules')
        self.surface=ReferenceSurface(config['radius_m'],config.get('surface'))
        self.atmosphere=SaturnAtmosphere(config['atmosphere'],self.surface) if 'atmosphere' in config else None
        self.properties=self._properties(self._masses())
        self.body=RigidBody(self.properties['inertia'],config['body_to_inertial'],config['body_rate_rad_s'])
        self.position=vector(config['position_m'],3,'Vehicle position');self.velocity=vector(config['velocity_m_s'],3,'Vehicle velocity')
        self.gravity=GravityField(config['mu_m3_s2'],config['radius_m'],config['gravity']);self._above(self.position)
        banks=config['selector_banks']
        if isinstance(banks,dict) and set(banks)=={'1','2','3'}:banks={int(k):v for k,v in banks.items()}
        self.fcc=FlightControlComputer(config['fcc']);self.selectors=FccSelectors(self.fcc,banks,config.get('selector_hardware'));self.ladder=AttitudeCommands()
        words=config['initial_ladder_words']
        if not isinstance(words,list) or len(words)!=3:raise ValueError('Three explicit initial ladder words required')
        self.initial=[decode(w) for w in words]
        if not isinstance(config['engines'],dict) or set(config['engines'])!=set(STAGES):raise ValueError('Three stage engine sets required')
        self.engines={}
        for stage,count in (('SIC',5),('SII',5),('SIVB',1)):
            rows=config['engines'][stage]
            if not isinstance(rows,list) or len(rows)!=count:raise ValueError('Physical engine count mismatch: '+stage)
            self.engines[stage]=[]
            for c in rows:
                if not isinstance(c,dict) or set(c)!={'location_body_m','engine_to_body','allocation','pitch_actuator','yaw_actuator'}:raise ValueError('Engine mount, allocation and actuators required')
                if not isinstance(c['allocation'],list) or len(c['allocation'])!=2:raise ValueError('Two allocation rows required')
                self.engines[stage].append(dict(location=vector(c['location_body_m'],3,'Engine mount'),orientation=quaternion(c['engine_to_body']),
                    allocation=[vector(r,3,'Engine allocation') for r in c['allocation']],pitch=RateLimitedActuator(c['pitch_actuator']),yaw=RateLimitedActuator(c['yaw_actuator'])))
        if not isinstance(config['releases'],dict) or set(config['releases'])!=({'SIC','SII','SII_AFT'}|({JETTISON_NAME} if self.propulsion.jettison else set())|({'TOWER'} if self.tower else set())|({'CM_ESCAPE'} if self.escape else set())):raise ValueError('All release definitions required')
        self.releases={}
        for name,c in config['releases'].items():
            if not isinstance(c,dict) or set(c)!={'retained_impulse_body_ns','application_point_body_m'}:raise ValueError('Release impulse and structural-datum point required')
            self.releases[name]={k:vector(v,3,'Release '+k) for k,v in c.items()}
        self.seconds=0.;self.fault=None;self.bodies=[];self.release_records=[];self.specific_dv=[0.,0.,0.]
        self.force=[0.,0.,0.];self.torque=[0.,0.,0.]
        self.pad=SaturnPad(config['pad'],self.position,self.velocity,self.body.attitude,self.body.rate,self.properties['center']) if 'pad' in config else None
        if self.pad and self.pad.ignition==0:self.propulsion.ground_ignite()

    def _masses(self,include=None):
        p=self.propulsion;result={'payload':p.payload}
        if self.tower:
            mass=self.tower['configuration']['mass_kg']
            if not self.tower['released']:result['payload']-=mass
            if not self.tower['released'] or include is not None:result['TOWER']=mass
        if self.escape:
            mass=self.escape.config['cm_mass_kg']
            if not self.escape.released:result['payload']-=mass
            if not self.escape.released or include is not None:result['CM_ESCAPE']=mass
        if p.jettison and (not p.jettison.released or include is not None):result[JETTISON_NAME]=p.jettison.config['mass_kg']-(p.solid.burned if p.solid else 0.)
        if p.ullage:
            result.update({'SIVB_APS'+str(i+1):e['propellant'] for i,e in enumerate(p.ullage.engines)})
        for name,s in p.stages.items():
            if s['attached'] or include is not None:
                for part,key in (('dry','dry_kg'),('fuel','fuel'),('oxidizer','oxidizer')):
                    result[name+'_'+part]=p.dry_mass(s) if part=='dry' else s[key]
        if p.stages['SII']['attached'] and not p.interstage_released or include is not None:
            result['SII_AFT']=p.stages['SII']['config']['aft_interstage_kg']
        if include is not None:result={k:result[k] for k in include}
        return {k:v for k,v in result.items() if v>0}

    def _properties(self,masses):
        mass=sum(masses.values());positive(mass,'Assembly mass')
        center=[sum(m*self.geometry[n]['center'][i] for n,m in masses.items())/mass for i in range(3)]
        inertia=[[0.]*3 for _ in range(3)]
        for name,m in masses.items():
            c=self.geometry[name];shift=parallel_axis(m,[a-b for a,b in zip(c['center'],center)])
            for i in range(3):
                for j in range(3):inertia[i][j]+=m*c['specific'][i][j]+shift[i][j]
        physical_inertia(inertia);tensor(inertia)
        return dict(mass=mass,center=center,inertia=inertia)

    def _above(self,p):
        if self.surface.level(p)<=0:raise ValueError('Surface crossing requires contact dynamics')

    def _recenter(self,properties):
        delta=[a-b for a,b in zip(properties['center'],self.properties['center'])]
        self.position=[a+b for a,b in zip(self.position,rotate(self.body.attitude,delta))]
        self.velocity=[a+b for a,b in zip(self.velocity,rotate(self.body.attitude,cross(self.body.rate,delta)))]
        self._above(self.position);self.body.inertia,self.body.factor=tensor(properties['inertia']);self.properties=properties

    def ground_ignite(self):
        if self.fault:raise ValueError(self.fault)
        if self.pad:raise ValueError('Pad ignition is driven by its configured ground sequence')
        self.propulsion.ground_ignite()

    def command_tower_jettison(self,circuit=1,origin='crew'):
        """Crew switch, not an invented LVDC tower command or timed mass edit."""
        if self.fault:raise ValueError(self.fault)
        if type(circuit) is not int or circuit not in (1,2) or origin not in ('crew','simulated_crew'):raise ValueError('Explicit redundant crew tower switch required')
        if not self.tower:raise ValueError('No configured launch-escape assembly')
        if self.propulsion.stages['SIC']['attached'] or not self.propulsion.interstage_released:raise ValueError('Nominal tower jettison requires second-plane separation; abort sequence is separate')
        if self.tower['released']:return
        if self.tower_power or self.tower['release_due'] is None:
            self.tower['requests'].append(dict(seconds=self.seconds,circuit=circuit,origin=origin))
            if self.tower_power:
                self.tower_power.command(circuit,self.seconds)
                self.tower['release_due']=min(self.tower_power.deadlines().values(),default=None)
            else:self.tower['release_due']=self.seconds+self.tower['configuration']['release_delay_s']
            self.tower['crew_due']=None

    def set_escape_power(self,circuit,powered):
        if self.fault or not self.escape or self.escape.released:raise ValueError('No attached escape firing power interface')
        self.escape.power.set_power(circuit,powered,self.seconds)

    def command_abort_tower_jettison(self):
        if self.fault or not self.escape or not self.escape.released or not self.escape.jettison or not self.escape.burnout():raise ValueError('Actual escape release, motor burnout and configured tower circuit required')
        self.escape.jettison.command(self.seconds)

    def set_abort_timer_power(self,circuit,powered):
        if self.fault or not self.escape or self.escape.sequence is None:raise ValueError('Healthy configured automatic abort timer required')
        self.escape.sequence.set_power(circuit,powered,self.seconds)
        self.escape.sequence.advance(self.seconds,self.escape.requested)

    def set_abort_tower_power(self,circuit,powered):
        if self.fault or not self.escape or not self.escape.jettison or self.escape.jettison.released:raise ValueError('Attached escaped-tower power circuit required')
        self.escape.jettison.power.set_power(circuit,powered,self.seconds)

    def set_abort_recovery_power(self,stage,circuit,powered):
        if self.fault or not self.escape or not self.escape.recovery:raise ValueError('Configured abort recovery power required')
        self.escape.recovery.set_power(stage,circuit,powered,self.seconds)

    def set_escape_canard_power(self,circuit,powered):
        if self.fault or not self.escape or not self.escape.canard:raise ValueError('Configured escape canard power required')
        self.escape.canard.set_power(circuit,powered,self.seconds)

    def set_tower_power(self,circuit,powered):
        if self.fault or not self.tower_power or self.tower['released']:raise ValueError('No attached tower power interface')
        self.tower_power.set_power(circuit,powered,self.seconds)
        self.tower['release_due']=min(self.tower_power.deadlines().values(),default=None)

    def _transaction_copy(self):
        """Copy evolving state, retaining read-only model definitions.

        These objects are read but never modified by integration/selector
        transactions. Public deepcopy still copies everything. Keeping static
        geometry and configuration out of the per-output copy avoids copying
        thousands of unchanged parameters at every flight-control boundary.
        """
        fixed=[self.config,self.geometry,self.releases,self.gravity,self.surface]
        fixed.extend(s['config'] for s in self.propulsion.stages.values())
        # These optional models read configuration during physical transactions;
        # state, event lists and failure latches still receive private copies.
        for name in ('command_receiver','restart_alert','fcc_power','telemetry_downlink','cm_panel','sii_control_routing','sii_pogo','qball','eds_rates','telemetry_calibration','iu_cooling','spacecraft_indications','sivb_hydraulics','sii_hydraulics','sic_cant'):
            component=getattr(self,name,None)
            if component is not None:
                fixed.append(component.config);fixed.extend(getattr(component,"events",[]))
                if name in ('spacecraft_indications','cm_panel'):fixed.extend(component.transitions)
        for stage in self.propulsion.stages.values():
            for name in ('passivation','point_level','repressurization','tank_vents','tank_feed','services','lox_pressure','fuel_pressure','feed_isolation'):
                if name in stage:
                    fixed.append(stage[name].config);fixed.extend(stage[name].events)
        if self.propulsion.ullage:
            for module in self.propulsion.ullage.engines:
                fixed.append(module['config'])
                fixed.extend(j['config'] for j in module.get('attitude',[]))
        if self.aps:
            fixed.extend((self.aps.config,self.aps.jets));fixed.extend(self.aps.contact_events)
        # Event entries are append-only evidence. Copy their containing lists,
        # but never recursively recopy earlier release matrices every slice.
        if self.escape and self.escape.jettison and self.escape.jettison.qualification:
            qualification=self.escape.jettison.qualification
            fixed.append(qualification.config);fixed.extend(qualification.observations)
        fixed.extend(self.release_records);fixed.extend(self.propulsion.events)
        fixed.append(self.fcc.configuration);fixed.extend(self.fcc.switches)
        if self.atmosphere:fixed.append(self.atmosphere)
        for bank in self.fcc.banks.values():
            for axis in bank.values():
                fixed.extend((axis['attitude'].sections,axis['rate'].sections))
        for rows in self.engines.values():
            for engine in rows:
                fixed.extend((engine['pitch'].configuration,engine['yaw'].configuration))
        for stage in self.propulsion.stages.values():
            if 'mixture' in stage:
                fixed.append(stage['mixture'].config);fixed.extend(stage['mixture'].events)
        if self.propulsion.continuous_vent:
            fixed.append(self.propulsion.continuous_vent.config);fixed.extend(self.propulsion.continuous_vent.events)
        if self.propulsion.start_preparation:
            fixed.append(self.propulsion.start_preparation.config);fixed.extend(self.propulsion.start_preparation.events)
        for body in self.bodies:
            fixed.extend((body.gravity,body.surface))
            if body.impact is not None:fixed.append(body.impact)
        return state_clone(self,{id(value):value for value in fixed})

    def consume_cm(self,frame):
        if self.fault:raise ValueError(self.fault)
        if not self.cm_control:raise ValueError('No CMC control connector configured')
        try:self.cm_control.receiver.consume(frame)
        except ValueError as error:self.fault=str(error);raise

    def _control_signals(self,errors):
        if not self.cm_control:return errors,self.body.rate
        p=self.propulsion
        coast=not p.stages['SIC']['attached'] and not p.stages['SII']['attached'] and not any(p.stages['SIVB']['commands']) and max(p.stages['SIVB']['fractions'])<1e-6
        return self.cm_control.signals(errors,self.body.rate,coast)

    def consume(self,frame):
        if self.fault:raise ValueError(self.fault)
        try:
            if not isinstance(frame,dict) or type(frame.get('cycle')) is not int:raise ValueError('Integer LVDC output cycle required')
            at=frame['cycle']*168/2048000
            if at<self.seconds-1e-8 or (frame.get('address') in CONTROL_PORTS or self.command_receiver and reset_strobe(frame)) and abs(at-self.seconds)>1e-8:raise ValueError('Exact ladder-output time and monotone wire stream required')
            # Unused ports only advance the stream ledger. They have no force
            # effect and need not create artificial dynamics substeps.
            result=self.ladder.consume(frame)
            if self.command_receiver and reset_strobe(frame):self.command_receiver.output(frame['address'],frame['value'],at)
            return result
        except ValueError as error:self.fault=str(error);raise

    def consume_selector(self,event):
        if self.fault:raise ValueError(self.fault)
        candidate=self._transaction_copy()
        try:
            prior_unmodeled=dict(candidate.propulsion.unmodeled)
            candidate.propulsion.consume(event)
            key=f"{ {0o2000000:'SIC',0o4000000:'SII',0o10000000:'SIVB',0o40000000:'IU'}[event['stage_mask']]}/{event['address']:03o}"
            old_unmodeled=prior_unmodeled.get(key,0)
            delivered=set()
            if candidate.selectors.consume(event,candidate.seconds) is not None:delivered.add('saturn_fcc_selectors')
            if candidate.telemetry_downlink and event['stage_mask']==0o40000000 and candidate.telemetry_downlink.command(event['address'],candidate.seconds):delivered.add(candidate.telemetry_downlink.__class__.__module__)
            if candidate.command_receiver and event['stage_mask']==0o40000000 and candidate.command_receiver.command(event['address'],candidate.seconds):delivered.add(candidate.command_receiver.__class__.__module__)
            if candidate.restart_alert and event['stage_mask']==0o40000000 and candidate.restart_alert.command(event['address'],candidate.seconds):delivered.add(candidate.restart_alert.__class__.__module__)
            if candidate.fcc_power and event['stage_mask']==0o40000000 and candidate.fcc_power.command(event['address'],candidate.seconds):delivered.add(candidate.fcc_power.__class__.__module__)
            if candidate.cm_control and event['stage_mask']==0o40000000 and candidate.cm_control.command(event['address'],candidate.seconds):delivered.add(candidate.cm_control.__class__.__module__)
            if candidate.sii_control_routing and event['stage_mask']==0o40000000 and candidate.sii_control_routing.command(event['address'],candidate.seconds):delivered.add(candidate.sii_control_routing.__class__.__module__)
            if candidate.qball and event['stage_mask']==0o40000000 and candidate.qball.command(event['address'],candidate.seconds):delivered.add(candidate.qball.__class__.__module__)
            if candidate.eds_rates and event['stage_mask']==0o40000000 and candidate.eds_rates.command(event['address'],candidate.seconds):delivered.add(candidate.eds_rates.__class__.__module__)
            if candidate.telemetry_calibration and candidate.telemetry_calibration.command({0o2000000:'SIC',0o4000000:'SII',0o10000000:'SIVB',0o40000000:'IU'}[event['stage_mask']],event['address'],candidate.seconds):delivered.add(candidate.telemetry_calibration.__class__.__module__)
            if candidate.iu_cooling and event['stage_mask']==0o40000000 and candidate.iu_cooling.command(event['address'],candidate.seconds):delivered.add(candidate.iu_cooling.__class__.__module__)
            if candidate.spacecraft_indications and event['stage_mask']==0o40000000 and candidate.spacecraft_indications.command(event['address'],candidate.seconds):delivered.add(candidate.spacecraft_indications.__class__.__module__)
            if candidate.aps and candidate.aps.consume_selector(event,candidate.seconds):delivered.add(candidate.aps.__class__.__module__)
            if candidate.sii_pogo and event['stage_mask']==0o4000000 and candidate.sii_pogo.command(event['address'],candidate.seconds):delivered.add(candidate.sii_pogo.__class__.__module__)
            if candidate.sivb_hydraulics and event['stage_mask']==0o10000000 and candidate.sivb_hydraulics.command(event['address'],candidate.seconds):delivered.add(candidate.sivb_hydraulics.__class__.__module__)
            if candidate.sii_hydraulics and event['stage_mask']==0o4000000 and candidate.sii_hydraulics.command(event['address'],candidate.seconds):delivered.add(candidate.sii_hydraulics.__class__.__module__)
            if candidate.sic_cant and event['stage_mask']==0o40000000 and candidate.sic_cant.command(event['address'],candidate.seconds):delivered.add(candidate.sic_cant.__class__.__module__)
            from saturn_selector_coverage import OWNERS
            import re
            required=set(re.findall(r'(?:^|; )([a-z][a-z0-9_]+)(?= \(|;|$)',OWNERS.get(key,'')))
            if candidate.propulsion.unmodeled.get(key,0)==old_unmodeled:
                # Stage-owned consumers have already processed the selector in
                # the transactional propulsion path. Require each named model.
                stage={0o2000000:'SIC',0o4000000:'SII',0o10000000:'SIVB',0o40000000:'IU'}[event['stage_mask']]
                components=list(candidate.propulsion.stages.get(stage,{}).values())+[candidate.propulsion.sic_protection,candidate.propulsion.start_preparation,candidate.propulsion.solid,candidate.propulsion.ullage,candidate.propulsion.jettison,candidate.propulsion.continuous_vent]
                configured={type(x).__module__ for x in components if x is not None}
                delivered.update(required&configured)
                if 'saturn_propulsion' in required:delivered.add('saturn_propulsion')
            row=candidate.selector_delivery.setdefault(key,dict(events=0,required_consumers=sorted(required),delivered_to=[],missing_consumers=[],missed_events=0,missing_ever=[]))
            row['events']+=1;row['delivered_to']=sorted(delivered)
            row['missing_consumers']=sorted(required-delivered) if required else ['unknown_selector']
            if row['missing_consumers']:row['missed_events']+=1
            row['missing_ever']=sorted(set(row['missing_ever'])|set(row['missing_consumers']))
        except ValueError as error:self.fault=str(error);raise
        self.__dict__.update(candidate.__dict__)

    def advance(self,seconds):
        seconds=positive(seconds,'time',zero=True)
        if self.fault:raise ValueError(self.fault)
        if not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone slices of at most 20 ms required')
        if seconds==self.seconds:return
        candidate=self._transaction_copy()
        try:
            while candidate.seconds<seconds:
                p=candidate.propulsion
                times=[s['separation_due'] for s in p.stages.values() if s['attached'] and s['separation_due'] is not None]
                if candidate.command_receiver and candidate.command_receiver.pending:times.append(candidate.command_receiver.pending['due'])
                if candidate.pad:
                    if candidate.seconds==candidate.pad.ignition and not p.stages['SIC']['starts']:p.ground_ignite()
                    times.extend((candidate.pad.ignition,candidate.pad.release))
                if p.interstage_due is not None:times.append(p.interstage_due)
                if p.jettison:
                    transition=p.jettison.next_transition()
                    if transition is not None:times.append(transition)
                if candidate.escape:
                    transition=candidate.escape.next_event()
                    if transition is not None:times.append(transition)
                if candidate.tower:
                    times.extend(t for t in (candidate.tower['crew_due'],candidate.tower['release_due']) if t is not None)
                end=min([seconds]+[t for t in times if candidate.seconds<t<seconds])
                candidate._slice(end)
            if candidate.pad and candidate.seconds==candidate.pad.ignition and not candidate.propulsion.stages['SIC']['starts']:candidate.propulsion.ground_ignite()
        except (ValueError,OverflowError) as error:self.fault=str(error);raise ValueError(self.fault) from error
        self.__dict__.update(candidate.__dict__)

    def _slice(self,end):
        dt=end-self.seconds;p=self.propulsion;before=self._masses();event_count=len(p.events)
        vent_impulse=p.continuous_vent.impulse if p.continuous_vent else 0.
        passivation=p.stages['SIVB'].get('passivation');passivation_impulse=passivation.impulse if passivation else 0.
        solid_impulses=[r['impulse'] for r in p.solid.rockets] if p.solid else []
        impulses={n:s['engine_impulse'][:] for n,s in p.stages.items()}
        ullage_impulses=[e['impulse'] for e in p.ullage.engines] if p.ullage else []
        aps_impulses=[[e['impulse'] for e in module['attitude']] for module in p.ullage.engines] if self.aps else []
        errors=[self.ladder.channels[n]['radians'] if self.ladder.channels[n]['received'] else self.initial[i] for i,n in enumerate(self.fcc.axes)]
        control_errors,control_rates=self._control_signals(errors)
        if self.aps:self.aps.command(self.seconds,control_errors,control_rates,p,powered=self.fcc_power is None or self.fcc_power.powered)
        pressure=self.atmosphere.pressure(self.position) if self.atmosphere and self.atmosphere.pressures else None
        # Explicit previous-slice specific force closes the settling loop.
        # Gravity alone cannot settle an orbiting tank. Refinement bounds lag.
        p.advance(end,pressure,self.force[0]/self.properties['mass'] if p.start_preparation else None)
        if self.command_receiver:self.command_receiver.advance(end)
        if self.restart_alert:self.restart_alert.advance(end)
        if self.iu_cooling:
            vented=self.iu_cooling.advance(end);p.payload-=vented;p.external_consumed_mass+=vented
            if self.iu_cooling.tripped:raise ValueError('IU thermal operating limit exceeded; guidance execution cannot continue')
        if self.spacecraft_indications:
            ullage=sum(e['impulse']-old for e,old in zip(p.ullage.engines,ullage_impulses)) if p.ullage else 0.
            if p.solid:ullage+=sum(e['impulse']-old for e,old in zip(p.solid.rockets,solid_impulses))
            self.spacecraft_indications.advance(end,sii_fractions=p.stages['SII']['fractions'],sivb_fraction=p.stages['SIVB']['fractions'][0],sii_attached=p.stages['SII']['attached'],sivb_attached=p.stages['SIVB']['attached'],aft_released=p.interstage_released,ullage_force_n=max(0.,ullage/dt))
        if self.sii_pogo:
            stage=p.stages['SII'];center=stage['config'].get('center_engine_index',0);prior_cutoff=self.sii_pogo.cutoff
            self.sii_pogo.advance(end,(stage['engine_impulse'][center]-impulses['SII'][center])/dt)
            if self.sii_pogo.cutoff and not prior_cutoff and stage['attached']:
                p._stop('SII',center=True,reason='pogo_backup');p._event('pogo_center_cutoff','SII')
        if self.escape and self.escape.advance(end,self.eds_rates.abort_latched,not self.tower['released']):
            mass=self.escape.config['cm_mass_kg']+self.tower['configuration']['mass_kg']
            p.payload-=mass;p.released_mass+=mass;self.tower.update(released=True,crew_due=None,release_due=None);p._event('escape_released','CM_ESCAPE')
        if self.tower and not self.tower['released']:
            t=self.tower
            if self.tower_power:self.tower_power.advance(end)
            if t['crew_due'] is None and t['release_due'] is None:
                cue=next((e for e in p.events[event_count:] if e['kind']=='aft_interstage_released'),None)
                delay=t['configuration']['automatic_crew_after_aft_release_s']
                if cue and delay is not None:t['crew_due']=end+delay
            if t['crew_due'] is not None and end>=t['crew_due']:
                # The cue is original stage separation; this switch operation
                # is explicitly an estimated crew procedure, not LVDC output.
                t['requests'].append(dict(seconds=end,circuit=1,origin='simulated_crew'))
                if self.tower_power:
                    self.tower_power.command(1,end)
                    t['release_due']=min(self.tower_power.deadlines().values(),default=None)
                else:t['release_due']=end+t['configuration']['release_delay_s']
                t['crew_due']=None
            if t['release_due'] is not None and end>=t['release_due']:
                mass=t['configuration']['mass_kg'];p.payload-=mass;p.released_mass+=mass
                t['released']=True;t['release_due']=None;p._event('tower_released','TOWER')
        if self.pad and self.seconds<self.pad.release and any(e['kind'] in ('separated','aft_interstage_released','ullage_package_released') for e in p.events[event_count:]):raise ValueError('Stage separation while held on pad is unsupported')
        after_burn=self._masses(before)
        middle={n:(m+after_burn.get(n,0))/2 for n,m in before.items()}
        self._recenter(self._properties(middle))
        errors=[self.ladder.channels[n]['radians'] if self.ladder.channels[n]['received'] else self.initial[i] for i,n in enumerate(self.fcc.axes)]
        control_errors,control_rates=self._control_signals(errors)
        output=self.fcc.step(dt,control_errors,control_rates,powered=self.fcc_power is None or self.fcc_power.powered)
        if self.sivb_hydraulics:self.sivb_hydraulics.advance(end,p.stages['SIVB']['fractions'][0])
        if self.sii_hydraulics:self.sii_hydraulics.advance(end,p.stages['SII']['fractions'])
        force=[0.,0.,0.];torque=[0.,0.,0.]
        for name,engines in self.engines.items():
            if name+'_dry' not in before:continue
            for i,e in enumerate(engines):
                command=mv(e['allocation'],output)
                if name=='SII' and self.sii_control_routing and not self.sii_control_routing.enabled:command=[0.,0.]
                if name=='SIC' and self.sic_cant:command=[a+b for a,b in zip(command,self.sic_cant.bias(i))]
                move_dt=dt
                if name=='SII' and self.sii_hydraulics:move_dt*=self.sii_hydraulics.time_fraction(i,dt,e['pitch'].rate+e['yaw'].rate)
                if name=='SIVB' and self.sivb_hydraulics:move_dt*=self.sivb_hydraulics.time_fraction(dt,e['pitch'].rate+e['yaw'].rate)
                prior=[e['pitch'].angle,e['yaw'].angle]
                pitch,yaw=prior
                if move_dt>0:
                    pitch=e['pitch'].step(move_dt/2,command[0]);yaw=e['yaw'].step(move_dt/2,command[1])
                    e['pitch'].step(move_dt/2,command[0]);e['yaw'].step(move_dt/2,command[1])
                if name=='SII' and self.sii_hydraulics:self.sii_hydraulics.consume(i,abs(e['pitch'].angle-prior[0])+abs(e['yaw'].angle-prior[1]))
                if name=='SIVB' and self.sivb_hydraulics:self.sivb_hydraulics.consume(abs(e['pitch'].angle-prior[0])+abs(e['yaw'].angle-prior[1]))
                thrust=(p.stages[name]['engine_impulse'][i]-impulses[name][i])/dt
                arm=[a-b for a,b in zip(e['location'],self.properties['center'])]
                f,t=engine_wrench(arm,e['orientation'],pitch,yaw,max(0.,thrust))
                force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
        if p.solid and JETTISON_NAME in before:
            for i,mount in enumerate(p.solid.config['rockets']):
                thrust=(p.solid.rockets[i]['impulse']-solid_impulses[i])/dt
                f=[x*thrust for x in mount['direction_body']];arm=[a-b for a,b in zip(mount['location_body_m'],self.properties['center'])]
                t=cross(arm,f);force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
        for i,mount in enumerate(self.ullage_mounts):
            thrust=(p.ullage.engines[i]['impulse']-ullage_impulses[i])/dt
            f=[x*thrust for x in mount['direction']];arm=[a-b for a,b in zip(mount['location'],self.properties['center'])]
            t=cross(arm,f);force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
        if self.aps:
            for i,rows in enumerate(self.aps.jets):
                for j,mount in enumerate(rows):
                    thrust=(p.ullage.engines[i]['attitude'][j]['impulse']-aps_impulses[i][j])/dt
                    f=[x*thrust for x in mount['direction']];arm=[a-b for a,b in zip(mount['location'],self.properties['center'])]
                    t=cross(arm,f);force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
        if passivation:
            # Fetch current component after any plant selector transactions;
            # the impulse is unburned nozzle discharge, separate from engines.
            passivation=p.stages['SIVB']['passivation'];mount=passivation.config
            thrust=(passivation.impulse-passivation_impulse)/dt
            f=[thrust*x for x in mount['direction_body']]
            arm=[a-b for a,b in zip(mount['location_body_m'],self.properties['center'])]
            t=cross(arm,f);force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
        if p.continuous_vent:
            mount=p.continuous_vent.config;thrust=(p.continuous_vent.impulse-vent_impulse)/dt
            f=[x*thrust for x in mount['direction_body']]
            arm=[a-b for a,b in zip(mount['location_body_m'],self.properties['center'])]
            t=cross(arm,f);force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
        if self.atmosphere:
            stage=next(n for n in STAGES if n+'_dry' in before)
            f,t=self.atmosphere.wrench(self.position,self.velocity,self.body.attitude,self.properties['center'],stage,self.body.rate)
            force=[a+b for a,b in zip(force,f)];torque=[a+b for a,b in zip(torque,t)]
        gravity_torque=self.gravity.torque(self.position,self.body.attitude,self.body.inertia)
        torque=[a+b for a,b in zip(torque,gravity_torque)]
        if self.pad and self.seconds<self.pad.release:
            midpoint,_,q,w=self.pad.state(self.seconds+dt/2,self.properties['center'])
            acceleration=cross(self.pad.omega,cross(self.pad.omega,midpoint))
            specific=[a-b for a,b in zip(acceleration,self.gravity.acceleration(midpoint))]
            total_body=rotate(inverse(q),[self.properties['mass']*x for x in specific])
            self.pad.force=[a-b for a,b in zip(total_body,force)]
            self.pad.torque=[a-b for a,b in zip(cross(w,mv(self.body.inertia,w)),torque)]
            force=total_body;torque=[a+b for a,b in zip(torque,self.pad.torque)]
            self.position,self.velocity,self.body.attitude,self.body.rate=self.pad.state(end,self.properties['center'])
        else:
            if self.pad:self.pad.force=[0.,0.,0.];self.pad.torque=[0.,0.,0.]
            half=copy.deepcopy(self.body);half.step(dt/2,torque);self.body.step(dt,torque)
            specific=rotate(half.attitude,[x/self.properties['mass'] for x in force])
            def derivative(y):
                self._above(y[:3]);g=self.gravity.acceleration(y[:3]);return y[3:]+[a+b for a,b in zip(g,specific)]
            y=self.position+self.velocity;a=derivative(y);b=derivative([x+dt*v/2 for x,v in zip(y,a)])
            c=derivative([x+dt*v/2 for x,v in zip(y,b)]);d=derivative([x+dt*v for x,v in zip(y,c)])
            z=vector([x+dt*(a[i]+2*b[i]+2*c[i]+d[i])/6 for i,x in enumerate(y)],6,'Integrated Saturn state')
            self._above(z[:3]);self.position=z[:3];self.velocity=z[3:]
        self.specific_dv=[a+dt*b for a,b in zip(self.specific_dv,specific)]
        new_escape_bodies=[]
        for body in self.bodies:
            if self.escape and body.name=='CM_ESCAPE':
                self.escape.step_body(body,dt,self.atmosphere)
                # Terminal contact freezes this released body; later timer/power
                # activity must not attempt a new physical split of the wreck.
                if self.escape.jettison and body.impact is None:
                    self.escape.jettison.observe_turnaround(body,self.atmosphere,self.escape.burnout(),self.escape.canard is not None and self.escape.canard.deployed_at is not None)
                    tower=self.escape.jettison.split(body,self.escape.config['cm_mass_kg'],end)
                    if tower is not None:
                        new_escape_bodies.append(tower)
                        if self.escape.canard:self.escape.canard.move_to_tower([self.escape.config['cm_mass_kg']/self.escape.jettison.record['prior_mass_kg']*x for x in self.escape.jettison.config['separation_body_m']],end)
            elif self.escape and self.escape.recovery and body.name=='CM_ABORT':self.escape.recovery.step_body(body,dt,self.atmosphere,self.escape.jettison.record['seconds'])
            elif self.escape and self.escape.jettison and body.name=='ESCAPE_TOWER':self.escape.jettison.step_body(body,dt,self.escape.canard,self.atmosphere,self.escape.release_seconds)
            else:body.step(dt)
        self.bodies.extend(new_escape_bodies)
        self._recenter(self._properties(after_burn));self.seconds=end
        if self.pad:self.pad.observe(end,self.position,self.body.attitude,self.properties['center'])
        remaining=after_burn
        for event in p.events[event_count:]:
            if event['kind'] not in ('separated','aft_interstage_released','ullage_package_released','tower_released','escape_released'):continue
            name=event['stage'] if event['kind'] in ('separated','tower_released','escape_released') else JETTISON_NAME if event['kind']=='ullage_package_released' else 'SII_AFT'
            ids={k for k in remaining if k.startswith(name+'_')} if name not in ('SII_AFT',JETTISON_NAME,'TOWER') else {name}
            if name=='CM_ESCAPE':ids={'CM_ESCAPE','TOWER'}
            if name=='SII':ids.add('SII_AFT')
            drop={k:m for k,m in remaining.items() if k in ids};keep={k:m for k,m in remaining.items() if k not in ids}
            if not drop:continue
            released=self._properties(drop);retained=self._properties(keep);r=self.releases[name]
            result=separate(retained['mass'],released['mass'],retained['inertia'],released['inertia'],
                [a-b for a,b in zip(released['center'],retained['center'])],
                [a-b for a,b in zip(r['application_point_body_m'],self.properties['center'])],r['retained_impulse_body_ns'],
                self.position,self.velocity,self.body.attitude,self.body.rate)
            a=result['retained'];b=result['released']
            self._above(a['position_m']);self._above(b['position_m'])
            self.bodies.append(ReleasedStage(name,b['mass_kg'],b['position_m'],b['velocity_m_s'],end,self.gravity.mu,self.gravity.radius,
                RigidBody(b['inertia_kg_m2'],b['body_to_inertial'],b['body_rate_rad_s']),self.gravity,self.surface))
            self.position=a['position_m'];self.velocity=a['velocity_m_s'];self.body=RigidBody(a['inertia_kg_m2'],a['body_to_inertial'],a['body_rate_rad_s'])
            self.properties=retained;remaining=keep;self.release_records.append(dict(name=name,seconds=end,mechanics=result))
        if not math.isclose(self.properties['mass'],p.mass,rel_tol=1e-12,abs_tol=1e-9):raise ValueError('Propulsion/geometry mass mismatch')
        if self.qball:
            arm=[a-b for a,b in zip(self.qball.config['mount_body_m'],self.properties['center'])]
            position=[a+b for a,b in zip(self.position,rotate(self.body.attitude,arm))]
            velocity=[a+b for a,b in zip(self.velocity,rotate(self.body.attitude,cross(self.body.rate,arm)))]
            rho,relative=self.atmosphere.air_state(position,velocity)
            self.qball.advance(end,rho,rotate(inverse(self.body.attitude),relative),self.qball.config['attachment']=='payload' or not self.tower['released'])
        if self.eds_rates:
            self.eds_rates.advance(end,self.body.rate,airborne=self.pad is None or end>=self.pad.release,sii_mode=not p.stages['SIC']['attached'],crew_enabled=self.eds_rates.config['crew_enabled'])
        if self.telemetry_calibration:
            samples={n:dict(thrust_fraction=sum(q['fractions'])/len(q['fractions']),fuel_fraction=q['fuel']/q['config']['fuel_kg'],oxidizer_fraction=q['oxidizer']/q['config']['oxidizer_kg']) for n,q in p.stages.items()}
            samples['IU']={n:.5+v/2 for n,v in zip(('roll_rate_normalized','pitch_rate_normalized','yaw_rate_normalized'),self.body.rate)}
            self.telemetry_calibration.advance(end,samples,dict({n:q['attached'] for n,q in p.stages.items()},IU=True))
        if self.telemetry_downlink:self.telemetry_downlink.advance(end,self.position,self.telemetry_calibration.words)
        if self.stage_downlinks:self.stage_downlinks.advance(end,self)
        if self.cm_panel:self.cm_panel.advance(end,self.spacecraft_indications.outputs,self.eds_rates.rate_lights)
        self.force=force;self.torque=torque

    def drain_inputs(self):
        rows=self.propulsion.drain_inputs()
        if self.command_receiver:rows.extend(self.command_receiver.drain_inputs())
        if self.iu_cooling:rows.extend(self.iu_cooling.drain_inputs())
        if self.cm_control:rows.extend(self.cm_control.drain_inputs(self.seconds))
        return rows

    def point_state(self,component,offset_from_component_m):
        """State of a supplied rigid instrument mount on retained structure.

        Position and material velocity include rotation about the changing
        COM. Callers must supply an actual IU mount and the reference-frame
        transform; no COM-to-IU equivalence or flight calibration is assumed.
        """
        if self.fault:raise ValueError(self.fault)
        if not isinstance(component,str) or component not in {'payload','SII_AFT','SIC_dry','SII_dry','SIVB_dry'} or component not in self._masses():
            raise ValueError('Instrument mount must name attached rigid structure')
        offset=vector(offset_from_component_m,3,'Instrument mount offset')
        point=[a+b for a,b in zip(self.geometry[component]['center'],offset)]
        arm=[a-b for a,b in zip(point,self.properties['center'])]
        position=vector([a+b for a,b in zip(self.position,rotate(self.body.attitude,arm))],3,'Instrument position')
        velocity=vector([a+b for a,b in zip(self.velocity,rotate(self.body.attitude,cross(self.body.rate,arm)))],3,'Instrument velocity')
        return dict(seconds=self.seconds,component=component,offset_from_component_m=offset,
                    position_m=position,velocity_m_s=velocity,body_to_inertial=self.body.attitude[:],
                    body_rate_rad_s=self.body.rate[:],flight_calibration_verified=False)

    def snapshot(self):
        return dict(selector_delivery=copy.deepcopy(self.selector_delivery),**({'command_receiver':self.command_receiver.snapshot()} if self.command_receiver else {}),**({'restart_alert':self.restart_alert.snapshot()} if self.restart_alert else {}),**({'fcc_power':self.fcc_power.snapshot()} if self.fcc_power else {}),**({'escape':self.escape.snapshot()} if self.escape else {}),**({'stage_downlinks':self.stage_downlinks.snapshot()} if self.stage_downlinks else {}),**({'tower_firing_power':self.tower_power.snapshot()} if self.tower_power else {}),seconds=self.seconds,tower=copy.deepcopy(self.tower),aps=self.aps.snapshot() if self.aps else None,surface=self.surface.snapshot(),pad=self.pad.snapshot(self.seconds) if self.pad else None,position_m=self.position[:],velocity_m_s=self.velocity[:],body=self.body.snapshot(),
                    mass_properties=copy.deepcopy(self.properties),propulsion=self.propulsion.snapshot(),fcc=self.fcc.snapshot(),
                    **({'telemetry_downlink':self.telemetry_downlink.snapshot()} if self.telemetry_downlink else {}),**({'cm_panel':self.cm_panel.snapshot()} if self.cm_panel else {}),**({'cm_control':self.cm_control.snapshot()} if self.cm_control else {}),**({'sii_control_routing':self.sii_control_routing.snapshot()} if self.sii_control_routing else {}),**({'qball':self.qball.snapshot()} if self.qball else {}),**({'eds_rates':self.eds_rates.snapshot(escape_sequencer_connected=self.escape is not None)} if self.eds_rates else {}),**({'telemetry_calibration':self.telemetry_calibration.snapshot(rf_transport_connected=self.telemetry_downlink is not None)} if self.telemetry_calibration else {}),**({'iu_cooling':self.iu_cooling.snapshot()} if self.iu_cooling else {}),**({'spacecraft_indications':self.spacecraft_indications.snapshot(cm_panel_connected=self.cm_panel is not None and self.cm_panel.config['connected'])} if self.spacecraft_indications else {}),**({'sivb_hydraulics':self.sivb_hydraulics.snapshot()} if self.sivb_hydraulics else {}),**({'sii_pogo':self.sii_pogo.snapshot()} if self.sii_pogo else {}),**({'sii_hydraulics':self.sii_hydraulics.snapshot()} if self.sii_hydraulics else {}),**({'sic_cant':self.sic_cant.snapshot()} if self.sic_cant else {}),ladder=self.ladder.snapshot(),selectors=self.selectors.snapshot(),released_bodies=[b.snapshot() for b in self.bodies],
                    actuators_rad={n:[[e['pitch'].angle,e['yaw'].angle] for e in rows] for n,rows in self.engines.items()},
                    releases=copy.deepcopy(self.release_records),force_body_n=self.force[:],torque_body_nm=self.torque[:],
                    com_specific_delta_velocity_inertial_m_s=self.specific_dv[:],fault=self.fault,
                    flight_calibration_verified=False,full_saturn_flight_validated=False)
