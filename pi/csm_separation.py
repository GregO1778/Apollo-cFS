"""Nominal crew CM/SM separation with finite delay and physical handover.

P62 asks the crew for separation; it does not fire an AGC output pyro. This
bench uses explicitly estimated redundant circuits, geometry and impulse.
The released SM coasts by default. An optional autonomous disposal controller
retains its RCS inventory after electrical disconnection from the CM.
"""
import copy,math
from csm_rcs_vehicle import CsmRcsVehicle
from rigid_body import RigidBody,separate,physical_inertia
from reference_frames import rotate,inverse
from staging import ReleasedStage


class CsmSeparation:
    def __init__(self,cm_configuration,*,distance_m,delay_s,impulse_n_s,provenance,circuits=None,power_response=None,disposal=None):
        for v in (distance_m,delay_s,impulse_n_s):
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:raise ValueError('Positive separation geometry, delay and impulse required')
        if not isinstance(provenance,str) or not provenance.strip():raise ValueError('Separation provenance required')
        self.cm=copy.deepcopy(cm_configuration);CsmRcsVehicle(self.cm)
        self.distance=distance_m;self.delay=delay_s;self.impulse=impulse_n_s;self.provenance=provenance
        self.circuits=copy.deepcopy(circuits)
        if circuits is not None:
            if not isinstance(circuits,dict) or set(circuits)!={'1','2'}:raise ValueError('Both separation circuits required')
            for c in circuits.values():
                if not isinstance(c,dict) or set(c)!={'powered','failed','delay_s'} or any(type(c[k]) is not bool for k in ('powered','failed')):raise ValueError('Explicit circuit power, failure and delay required')
                if type(c['delay_s']) not in (int,float) or not math.isfinite(c['delay_s']) or c['delay_s']<=0:raise ValueError('Positive finite circuit delay required')
        self.circuit_events=[];self.fired=set()
        self.due=None;self.commanded=None;self.released=None;self.record=None;self.fault=None
        self.disposal_config=copy.deepcopy(disposal);self.disposal=None
        if disposal is not None:
            from sm_disposal import validate
            validate(disposal)
        self.power=None
        if power_response is not None:
            from cm_pyro_power import CmPyroPower
            self.power=CmPyroPower(circuits,power_response)

    def propagate(self,vehicle,frames,end_cycle,hz):
        """Advance the owned wire interval and both bodies across timed release.

        Return the current retained vehicle (CM/SM before release, CM after).
        A failed interval commits neither body nor separation bookkeeping.
        Original CPU execution is external and must never be replayed on failure.
        """
        if self.fault:raise ValueError(self.fault)
        try:
            if type(hz) not in (int,float) or not math.isfinite(hz) or hz<=0:raise ValueError('Positive guidance clock required')
            if type(end_cycle) is not int or end_cycle<0 or end_cycle/hz<vehicle.seconds:raise ValueError('Monotone guidance boundary required')
            if not isinstance(frames,list):raise ValueError('Complete output ledger required')
            for row in frames:
                if not isinstance(row,dict) or type(row.get('cycle')) is not int:raise ValueError('Integer output cycles required')
            sequence=copy.deepcopy(self);candidate=vehicle._transaction_copy()
            if sequence.power and sequence.released is None:
                sequence.power._boundary(vehicle.seconds)
            if sequence.due is not None and sequence.released is None and end_cycle/hz>=sequence.due:
                release_cycle=math.ceil(sequence.due*hz)
                candidate.propagate([r for r in frames if r['cycle']<=release_cycle],release_cycle,hz)
                candidate=sequence.finish(candidate)
                candidate.propagate([r for r in frames if r['cycle']>release_cycle],end_cycle,hz)
            else:
                candidate.propagate(frames,end_cycle,hz)
                if sequence.power and sequence.released is None:sequence.power.advance(candidate.seconds)
            if sequence.released:
                while sequence.released.impact is None and end_cycle/hz-sequence.released.seconds>1e-12:
                    duration=min(.02,end_cycle/hz-sequence.released.seconds)
                    if sequence.disposal:sequence.disposal.step(sequence.released,duration)
                    else:sequence.released.step(duration)
            if sequence.disposal:sequence.record['disposal']=sequence.disposal.snapshot()
            self.__dict__.update(sequence.__dict__)
            return candidate
        except Exception as error:
            self.fault=str(error);raise

    @staticmethod
    def _quiescent(vehicle):
        if vehicle.fault or vehicle.sps is None:raise ValueError('Healthy attached CM/SM required')
        if vehicle.words[0o11]&0o10000 or vehicle.words[5] or vehicle.words[6] or vehicle.sps.command or vehicle.sps.fraction>1e-8 or any(j['commanded'] or j['level']>1e-8 for j in vehicle.rcs.jets):
            raise ValueError('Nominal separation requires quiescent propulsion')

    def command(self,vehicle,circuit=1):
        if self.fault:raise ValueError(self.fault)
        if type(circuit) is not int or circuit not in (1,2):raise ValueError('Known redundant crew separation circuit required')
        if self.released is not None:return
        if self.circuits is None:
            if self.commanded is not None:return
            self._quiescent(vehicle)
            self.commanded=dict(seconds=vehicle.seconds,circuit=circuit,origin='crew');self.due=vehicle.seconds+self.delay
            return
        if circuit in self.fired:return
        self._quiescent(vehicle)
        if self.power:
            self.power.command(circuit,vehicle.seconds)
            c=self.power.channels[str(circuit)]
            self.circuit_events.append(dict(seconds=vehicle.seconds,circuit=circuit,powered=c['powered'],failed=c['failed'],accepted=c['powered'] and not c['failed'],contact_latched=True))
            self.fired.add(circuit);self._power_deadline();return
        c=self.circuits[str(circuit)]
        event=dict(seconds=vehicle.seconds,circuit=circuit,powered=c['powered'],failed=c['failed'],accepted=c['powered'] and not c['failed'])
        self.circuit_events.append(event);self.fired.add(circuit)
        if event['accepted']:
            due=vehicle.seconds+c['delay_s'];event['due']=due
            if self.due is None or due<self.due:
                self.commanded=dict(seconds=vehicle.seconds,circuit=circuit,origin='crew');self.due=due

    def _power_deadline(self):
        due=self.power.deadlines()
        if due:
            name=min(due,key=lambda n:(due[n],int(n)))
            self.due=due[name]
            self.commanded=dict(seconds=self.power.channels[name]['commanded_at'],circuit=int(name),origin='crew')
        else:self.due=None;self.commanded=None

    def set_power(self,vehicle,circuit,powered):
        """Independent supply change at a coupled boundary; no instantaneous release."""
        if self.fault:raise ValueError(self.fault)
        if self.power is None:raise ValueError('Configure explicit estimated firing-energy response first')
        if self.released is not None:raise ValueError('CM/SM separation already completed')
        self.power.set_power(circuit,powered,vehicle.seconds)
        self._power_deadline()


    def finish(self,vehicle):
        if self.fault:raise ValueError(self.fault)
        if self.due is None or vehicle.seconds+1e-9<self.due:raise ValueError('Separation delay not complete')
        if self.released is not None:raise ValueError('CM/SM already separated')
        self._quiescent(vehicle)
        power=copy.deepcopy(self.power)
        if power:
            power.advance(vehicle.seconds)
            if not any(c['fired_at'] is not None for c in power.channels.values()):raise ValueError('Firing energy has not reached its threshold')
        candidate=CsmRcsVehicle(self.cm)
        if candidate.gravity.mu!=vehicle.gravity.mu or candidate.gravity.radius!=vehicle.gravity.radius:
            raise ValueError('CM and attached vehicle gravity must agree')
        candidate.gravity=copy.deepcopy(vehicle.gravity)
        candidate.config['gravity']=copy.deepcopy(vehicle.config['gravity'])
        if 'third_body_ephemeris' in vehicle.config:candidate.config['third_body_ephemeris']=copy.deepcopy(vehicle.config['third_body_ephemeris'])
        else:candidate.config.pop('third_body_ephemeris',None)
        total=vehicle.dry+vehicle.rcs.fuel+vehicle.sps.mass
        retained=candidate.dry+candidate.rcs.fuel;released=total-retained
        if released<=0:raise ValueError('CM exceeds attached vehicle inventory')
        d=[-self.distance,0.,0.];reduced=retained*released/total
        # Subtract the retained intrinsic tensor and both parallel-axis terms.
        sm_inertia=[[vehicle.body.inertia[i][j]-candidate.body.inertia[i][j]-
                     reduced*((self.distance**2 if i==j else 0)-d[i]*d[j])
                     for j in range(3)] for i in range(3)]
        physical_inertia(sm_inertia)
        mechanics=separate(retained,released,candidate.body.inertia,sm_inertia,d,[0.,0.,0.],
                           [self.impulse,0.,0.],vehicle.position,vehicle.velocity,
                           vehicle.body.attitude,vehicle.body.rate)
        cm,sm=mechanics['retained'],mechanics['released']
        candidate.position=cm['position_m'];candidate.velocity=cm['velocity_m_s']
        candidate.body=RigidBody(cm['inertia_kg_m2'],cm['body_to_inertial'],cm['body_rate_rad_s'])
        candidate.seconds=vehicle.seconds;candidate.sequence=vehicle.sequence;candidate.last_cycle=vehicle.last_cycle
        if vehicle.entry_environment and candidate.entry_environment:
            # Continue the same aerodynamic/heating history across release.
            candidate.entry_environment=copy.deepcopy(vehicle.entry_environment)
        if vehicle.navigation:
            # Keep the same physical IMU, platform, counters and servo state.
            # Its lever changes because the retained COM is different.
            candidate.navigation=copy.deepcopy(vehicle.navigation)
            offset=[-released*x/total for x in d]
            candidate.navigation.arm=[a-b for a,b in zip(vehicle.navigation.arm,offset)]
            candidate.navigation.config=copy.deepcopy(vehicle.navigation.config)
            candidate.navigation.config['location_body_m']=candidate.navigation.arm[:]
            candidate.config['navigation']=copy.deepcopy(candidate.navigation.config)
            # Common application point gives this axial impulse no torque.
            # Sensor delta-V equals retained COM impulse / retained mass.
            dv=rotate(inverse(candidate.navigation.stable),rotate(vehicle.body.attitude,[self.impulse/retained,0.,0.]))
            candidate.navigation.impulse(dv)
        detached=ReleasedStage('SM',released,sm['position_m'],sm['velocity_m_s'],vehicle.seconds,
                               vehicle.gravity.mu,vehicle.gravity.radius,
                               rigid=RigidBody(sm_inertia,sm['body_to_inertial'],sm['body_rate_rad_s']),gravity=vehicle.gravity)
        # No old SM output latch is routed into the newly enabled CM jet bank.
        candidate.words={k:0 for k in candidate.words}
        if self.disposal_config is not None:
            from sm_disposal import SmDisposal
            self.disposal=SmDisposal(self.disposal_config,vehicle.rcs,vehicle.seconds)
            self.disposal.rcs.relocate([retained*x/total for x in d])
        self.released=detached;self.record=dict(seconds=vehicle.seconds,command=self.commanded,
            mechanics=mechanics,provenance=self.provenance,SM_control_disconnected=True,
            independent_SM_disposal_control=self.disposal is not None,historical_separation_validated=False)
        if self.circuits is not None:self.record['circuits']=dict(configuration=copy.deepcopy(self.circuits),events=copy.deepcopy(self.circuit_events),model='Deterministic grouped engineering fault injection; not cartridge or bus physics')
        if power:
            self.power=power
            self.record['circuits']['power_response']=power.snapshot()
        return candidate
