"""Transactional CM/LM contact boundary with physical LM sensor feedback.

Both vehicles must already be initialized in the same Moon-centered inertial
frame and epoch. This boundary neither initializes flight programs nor supplies
rendezvous guidance. Caller supplies current LM output telemetry and AGS bits;
CM output words are retained by its own original-engine coupling.
"""
import copy,math
from lm_flight_coupling import CHANNELS
from imu_fine_torquer import ImuFineTorquer
from csm_rcs_vehicle import CsmRcsVehicle
from lunar_environment import LunarEnvironment
from spacecraft_docking import DockingJoint


class CmLmDocking:
    def __init__(self,cm,lm,joint,frame_basis):
        if not isinstance(cm,CsmRcsVehicle) or not isinstance(lm,LunarEnvironment) or not isinstance(joint,DockingJoint):
            raise ValueError('Physical CM, LM and docking joint required')
        if not isinstance(frame_basis,str) or not frame_basis.strip():raise ValueError('Shared inertial frame provenance required')
        if lm.rigid is None:raise ValueError('LM rigid-body dynamics required')
        if type(cm.gravity) is not type(lm.gravity):raise ValueError('Both vehicles require the same gravity model')
        if (cm.gravity.mu,cm.gravity.radius,cm.gravity.config)!=(lm.gravity.mu,lm.gravity.radius,lm.gravity.config):
            raise ValueError('Common lunar gravity field required')
        if getattr(cm.gravity,'ephemeris',None)!=getattr(lm.gravity,'ephemeris',None):raise ValueError('Common third-body ephemeris required')
        if abs(cm.seconds-lm.seconds)>1e-8:raise ValueError('Common spacecraft epoch required')
        self.cm=cm;self.lm=lm;self.joint=joint;self.frame_basis=frame_basis;self.fault=None
        self.lm_sequence=0;self.lm_last_cycle=-1

    def propagate(self,cm_frames,lm_frames,lm_state,start_cycle,end_cycle,hz,ags_discretes=0o777777):
        """Merge two complete AGC wire ledgers on their shared cycle clock.

        Inputs must describe an already aligned common physical epoch. This
        method propagates captured outputs, never advances either CPU or writes
        flight memory. Deliver returned LM sensor counts at the next barrier;
        CM navigation retains its own pending feedback counts.
        """
        if self.fault:raise ValueError(self.fault)
        candidate=copy.deepcopy(self);current=copy.deepcopy(lm_state)
        totals=dict(pipa=[0,0,0],asa=[0,0,0])
        if self.lm.asa_gyro_cal is not None:totals['asa_gyro']=[0,0,0]
        try:
            if type(hz) not in (int,float) or not math.isfinite(hz) or hz<=0:raise ValueError('Positive common AGC frequency required')
            if type(start_cycle) is not int or type(end_cycle) is not int or start_cycle<0 or not start_cycle<end_cycle<=start_cycle+math.ceil(.02*hz):raise ValueError('Bounded common cycle interval required')
            if abs(self.cm.seconds-start_cycle/hz)>1e-8 or abs(self.lm.seconds-start_cycle/hz)>1e-8:raise ValueError('Wire interval must begin at shared vehicle epoch')
            if not isinstance(current,dict):raise ValueError('LM output telemetry required')
            if type(current.get('channel12')) is not int or not 0<=current['channel12']<=0o77777:raise ValueError('LM channel 12 baseline required')
            if current['channel12']&0o20:raise ValueError('Complete LM CDU zeroing before coupled flight')
            if type(ags_discretes) is not int or not 0<=ags_discretes<=0o777777:raise ValueError('Invalid AGS discrete word')
            events=[]
            for target,rows in enumerate((cm_frames,lm_frames)):
                if not isinstance(rows,list):raise ValueError('Complete output ledger required')
                previous=start_cycle
                for index,row in enumerate(rows):
                    if not isinstance(row,dict) or any(type(row.get(k)) is not int for k in ('sequence','cycle','address','value')):raise ValueError('Integer complete output frame required')
                    if not previous<=row['cycle']<=end_cycle:raise ValueError('Ordered output cycles inside boundary required')
                    if not 0<=row['address']<=0o777 or not 0<=row['value']<=0o77777:raise ValueError('Invalid AGC output word')
                    previous=row['cycle'];events.append((row['cycle'],target,index,row))
            servo=candidate.lm.imu_coarse_servo
            if servo is not None:servo.consume(0o12,current['channel12'])
            engine=candidate.lm.descent_engine
            if engine is not None and engine.baseline is None:
                values=tuple(current.get('throttle',{}).get(k) for k in ('positive','negative','zero'))
                if any(type(v) is not int or v<0 for v in values):raise ValueError('Initial throttle counters required')
                engine.baseline=values
            def advance(until):
                while until-candidate.cm.seconds>1e-12:
                    signals=candidate._step_transaction_body(min(.02,until-candidate.cm.seconds),ags_discretes,current)
                    for name in totals:
                        for axis,n in enumerate(signals[name]):totals[name][axis]+=n
            for cycle,target,index,row in sorted(events):
                # Validate every journal entry, but display/bank-switch writes
                # do not introduce physical integration boundaries.
                physical=row['address'] in (candidate.cm.PHYSICAL_OUTPUTS if target==0 else set(CHANNELS)|{0o174,0o175,0o176,0o177,0o255})
                if physical:advance(cycle/hz)
                if target==0:candidate.cm.consume(row,hz);continue
                if row['sequence']!=candidate.lm_sequence+1 or cycle<candidate.lm_last_cycle:raise ValueError('Missing or reversed LM output frame')
                address,value=row['address'],row['value'];torquer=candidate.lm.imu_fine_torquer
                servo=candidate.lm.imu_coarse_servo
                if address==0o12 and value&0o20:raise ValueError('LM CDU zero during coupled flight requires realignment')
                if address in (0o174,0o175,0o176):
                    if servo is None and value not in (0,0o77777):raise ValueError('Coupled LM coarse alignment requires a physical coarse servo')
                    if servo is not None:servo.consume(address,value)
                if address==0o255:
                    if value not in (0o15,0o16,0o17):raise ValueError('Invalid throttle edge')
                    name={0o15:'positive',0o16:'negative',0o17:'zero'}[value]
                    if not isinstance(current.get('throttle'),dict) or type(current['throttle'].get(name)) is not int:raise ValueError('Throttle counter baseline required')
                    current['throttle'][name]+=1
                elif address==0o177:
                    ImuFineTorquer.decode(value)
                    if torquer is None:raise ValueError('LM fine torquer model required')
                    candidate.lm.stable=torquer.apply(candidate.lm.stable,value)
                elif address in CHANNELS:
                    current[CHANNELS[address]]=value
                    if address==0o12 and servo is not None:servo.consume(address,value)
                candidate.lm_sequence=row['sequence'];candidate.lm_last_cycle=cycle
            advance(end_cycle/hz)
        except (ValueError,TypeError,OverflowError) as error:
            self.fault=str(error);raise
        self.cm.__dict__.update(candidate.cm.__dict__);self.lm.__dict__.update(candidate.lm.__dict__)
        self.joint.__dict__.update(candidate.joint.__dict__)
        self.lm_sequence=candidate.lm_sequence;self.lm_last_cycle=candidate.lm_last_cycle
        return dict(**totals,output_state=current,engine_on=self.lm.engine)

    def _step_transaction_body(self,dt,ags_discretes,lm_state=None):
        """Advance an already-isolated candidate; caller owns rollback/commit."""
        a,b,j=self.cm,self.lm,self.joint
        # The probe contact model has no far-field collision geometry.
        # A remote spacecraft crossing the infinite port plane is not
        # contact. Use the same conservative 20 m COM neighborhood as
        # the established continuous CM approach. Captured/released joints
        # still evaluate normally so their loads clear on release.
        independent=getattr(self,'origin_transfer',None) is not None
        if independent:
            if j.phase!='released' or any(j.ring_latches) or a.external_wrench is not None or b.external_wrench is None or any(b.external_wrench['force_inertial_n']) or any(b.external_wrench['torque_body_nm']):
                raise ValueError('Independent origins require a released load-free connector')
            aa=bb=None
        elif j.phase=='open' and math.dist(a.position,b.position)>=20.:
            aa=bb=([0.,0.,0.],[0.,0.,0.])
        else:aa,bb=j.evaluate(a,b,dt)
        if not independent:a.set_external_wrench(*aa);b.set_external_wrench(*bb)
        a.step(dt);signals=b.step(dt,ags_discretes,lm_state)
        if abs(a.seconds-b.seconds)>1e-8:raise ValueError('Docking boundary lost shared epoch')
        return signals

    def step(self,dt,ags_discretes,lm_state=None):
        if self.fault:raise ValueError(self.fault)
        # A public step still isolates both bodies and the joint. A wire
        # transaction already owns a full candidate and calls the body above
        # directly, avoiding a redundant deep copy at every physical edge.
        candidate=copy.copy(self)
        candidate.cm,candidate.lm,candidate.joint=copy.deepcopy((self.cm,self.lm,self.joint))
        try:signals=candidate._step_transaction_body(dt,ags_discretes,lm_state)
        except (ValueError,TypeError,OverflowError) as error:
            self.fault=str(error);raise
        self.cm.__dict__.update(candidate.cm.__dict__);self.lm.__dict__.update(candidate.lm.__dict__)
        self.joint.__dict__.update(candidate.joint.__dict__)
        return signals

    def snapshot(self):
        return dict(seconds=self.cm.seconds,frame_basis=self.frame_basis,
                    **({'origin_transfer':copy.deepcopy(self.origin_transfer)} if getattr(self,'origin_transfer',None) is not None else {}),
                    cm=self.cm.snapshot(),lm=self.lm.snapshot(),joint=self.joint.snapshot(),
                    fault=self.fault,lm_output_sequence=self.lm_sequence,
                    lm_last_output_cycle=self.lm_last_cycle,historical_flight_validated=False)
