"""V47 on the existing P12 computers. No CPU or vehicle recreation."""
from ags_retained_recovery import RecoverySession
from ags_recovery_clock import correction,decode
from v47_recovery_dialogue import enter,readback
from v47_navigation import assess_transfer
from v47_cfs_acceptance import signed18
from agc_state_units import decode_arithmetic
from guidance_recovery_gate import propagate


class LiveSession(RecoverySession):
    def __init__(self,lm,coupling):
        super().__init__(getattr(lm,'bridge',None))
        self.computers={'LM':lm,'AGS':coupling.backup}
        self.freefall=False
        self.coupling=coupling
        self.sequence=round(coupling.model.elapsed*50)
        self.observing=False

    def advance(self,seconds):
        for _ in range(round(seconds*50)):
            self.coupling.advance(.02)
            self.sequence+=1
            if self.observing:
                self.pump()


def qualify(lm,plant,coupling,advance,context):
    s=LiveSession(lm,coupling)
    def display():return lm.status()['dsky']
    def clock():
        return dict(sequence=s.sequence,physical_seconds=s.sequence/50,
                    words=[s.memory(0o377),s.memory(0o353)])
    def lmclock():
        return decode_arithmetic([lm.lib.cpu_memory(0,a) for a in (0o24,0o25)],2**28/100)
    from spacecraft_controls import contact_events
    for e in contact_events(0,dict(pgns_controls_lm=True,attitude_auto=False,attitude_hold=True,engine_armed=False)):
        lm.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
    for action in ('PRO','00E','KRV37E00E','V34E','KRV37E00E'):
        if display()['program']=='00':break
        if action=='PRO':lm.command(dict(command='key',key='PRO'))
        else:
            for k in action:s.key(dict(K='KEY REL',R='RSET',V='VERB',E='ENTER').get(k,k))
        s.advance(5)
        print(action,display(),flush=True)
    print('P00',display(),lmclock(),plant.elapsed,flush=True)
    from agc_p27 import apply_physical_state
    # Simulated tracking update of the real retained trajectory. No changes to
    # the physical vehicle or the CPU clock, and no direct memory writes.
    load_epoch=lmclock()
    load=apply_physical_state(lm,'LM',plant.position[:],plant.velocity[:],load_epoch)
    s.sequence=round(plant.elapsed*50)
    lm.command(dict(command='navigation_enable'))
    s.begin_navigation_observation()
    s.observing=True
    coupling.zero_recovery=True
    s.pump()
    for contact in (0o757777,0o777777):
        s.command('AGS','input',5,contact)
        s.advance(1.1)
    s.command('AGS','deda_buffer',0o414,10000)
    s.advance(3)
    observations=[]
    prior=clock()
    for _ in range(230):
        s.advance(.02)
        now=clock()
        if now['words'][0]!=prior['words'][0]:
            observations.append(dict(now,prior=prior))
            if len(observations)==2:break
        prior=now
    offset=round((lmclock()-s.sequence/50)*50)/50
    plan=correction(observations,offset,offset,allow_hours=True)
    print('K',plan,flush=True)
    enter(s,display)
    for k in plan['keys']:s.key({'V':'VERB','E':'ENTER'}.get(k,k))
    readback(s,display,plan['registers'])
    s.command('LM','input',0o32,0o57777)
    s.advance(.2)
    s.command('LM','input',0o32,0o77777)
    for _ in range(3000):
        s.advance(.02)
        if display()['verb']=='50' and display()['noun']=='16':
            proof=assess_transfer(dict(passed=True,receiver_history=s.history))
            if proof['passed']:break
    else:raise ValueError(('No verified V47',display(),s.link.accepted,s.history[-1:]))
    s.key('ENTER')
    alignment=s.align_after_reset()
    s.advance(2)
    delta=decode(clock()['words'])+plan['seconds']-lmclock()
    actual=[signed18(s.memory(a))*64*.3048 for a in range(0o340,0o343)]
    actual.extend(signed18(s.memory(a))*.3048/16 for a in range(0o360,0o363))
    print('FP8 epoch offset',delta,flush=True)
    if abs(delta)>2.1:raise ValueError('Navigation epoch is stale')
    propagated=propagate(plant.position+plant.velocity,delta,plant.mu)
    # V47 transmits in the P51 reference frame stored by the flight program.
    # The ideal geometric landing frame is not the optical solution.
    init=lm.status()['pgns_initialization']
    w=init['reference_matrix']
    matrix=[[decode_arithmetic(w[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
    expected=[sum(matrix[i][j]*propagated[k+j] for j in range(3)) for k in (0,3) for i in range(3)]
    # Existing calibrated handoff envelope for omitted gravity terms.
    age=lmclock()-load_epoch
    bounds=[512*.3048+.001*age**2]*3+[.5*.3048+.002*age]*3
    errors=[a-b for a,b in zip(actual,expected)]
    print('NAV',delta,actual,expected,errors,flush=True)
    if coupling.recovery_start is not None:raise ValueError("CDU still reacquiring")
    qualified=(0<=age<=300 and abs(delta)<=2.1 and init['reference_matrix_valid']==1
               and all(abs(x)<=bound for x,bound in zip(errors,bounds)))
    return dict(bounds=bounds,age=age,matrix=matrix,tracking_update=load,zero_events=coupling.zero_events,qualified=qualified,transfer=proof,alignment=alignment,clock=plan,
                delta=delta,errors=errors,actual=actual,expected=expected)


def powered_return(lm,plant,coupling,advance,context):
    proof=qualify(lm,plant,coupling,advance,context)
    if not proof['qualified']:
        raise ValueError(('FP8 state exceeds navigation limits',proof['errors']))
    if not plant.separated or len(plant.stage_events)!=1 or plant.engine:
        raise ValueError('Expected post-P12 retained vehicle')
    s=LiveSession(lm,coupling)
    s.mode(10000,16384)
    def switch(backup):
        for _ in range(500):
            state=lm.status()
            jets=plant.rcs
            mature=all(not on or jets.seconds-start>=jets.timing['minimum_pulse_s']
                       for on,start in zip(jets.electrical,jets.on_since))
            if mature and not ((state['channel5']|state['channel6'])&255):
                break
            s.advance(.02)
        else:raise ValueError('No safe guidance transfer window')
        channel=state['channel30']
        value=((channel|0o1000)&~4) if backup else ((channel|0o14)&~0o1000)
        s.command('LM','input',0o30,value)
        if lm.status()['channel30']!=value:raise ValueError('Authority contact mismatch')
    switch(True)
    from rigid_body import cross
    # Conservative upper estimate of the angular acceleration of a jet pair.
    torques=[cross(j['location_body_m'],[x*j['thrust_n'] for x in j['direction_body']]) for j in plant.rcs.jets]
    accel=[2*max(abs(t[k]) for t in torques)/plant.rigid.inertia[k][k] for k in range(3)]
    plant.ags_atca.config.update(mode_control='auto',translation_control=True,
        pulse_acceleration_rad_s2=accel,dead_band_switch='MIN')
    plant.ags_atca.joint_ullage=True
    start=plant.elapsed
    initial=plant.fuel
    samples=[]
    def sample():
        s.advance(.02)
        state=lm.status()
        engine=plant.ascent_engine
        samples.append(dict(seconds=plant.elapsed-start,authority=engine.authority,
            mode=plant.ags_atca.mode,force=engine.force,fuel=plant.fuel,
            discrete=coupling.backup.status()['ports'][16],channel30=state['channel30'],
            rate=plant.rate[:],lm_cycles=state['cycles'],ags_cycles=coupling.backup.status()['cycles']))
    thc=lm.status()['input31']
    s.command('LM','input',0o31,thc&~0o100)
    first_thrust=None
    for i in range(1500):
        if i==50:s.command('LM','input',0o30,lm.status()['channel30']&~0o10)
        sample()
        if plant.engine and first_thrust is None:first_thrust=i
        if i%50==49:
            samples[-1]['fp8']=[s.memory(n) for n in (0o400,0o614,0o67,0o370,0o500)]
            print('abort',samples[-1],flush=True)
        if first_thrust==i:s.command('LM','input',0o31,thc|0o100)
        if first_thrust is not None and not plant.engine and plant.ascent_engine.force==0:break
    automatic=first_thrust is not None and not plant.engine and not plant.ascent_engine.force and s.memory(0o400)==0
    s.command('LM','input',0o31,thc|0o100)
    plant.ags_atca.config['mode_control']='attitude_hold'
    for _ in range(100):sample()
    s.mode(0,0)
    if plant.engine or plant.ascent_engine.force:raise ValueError('APS still firing')
    switch(False)
    for _ in range(100):sample()
    checks=dict(automatic=automatic,qualified=proof['qualified'],powered=any(x['force']>0 and x['authority']=='ags' for x in samples),
                reserve=0<plant.fuel<initial,cutoff=all(x['force']==0 for x in samples[-150:]),
                handback=all(x['authority']=='pgns' and x['channel30']&0o1004==4 for x in samples[-100:]),
                single_stage=len(plant.stage_events)==1,
                clocks=all(b['lm_cycles']>a['lm_cycles'] and b['ags_cycles']>a['ags_cycles'] for a,b in zip(samples,samples[1:])))
    return dict(passed=all(checks.values()),checks=checks,proof=proof,samples=samples,
                scope='Interrupted ascent backup maneuver with automatic cutoff, nominal landed precursor')


if __name__=='__main__':
    import argparse,json
    from pathlib import Path
    from original_runtime import Computer
    from lm_powered_acceptance import run_ascent
    from assess_landed_fp8 import assess_interruption
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():raise FileExistsError(args.output)
    result=run_ascent(.02,continuous_epoch=True,landed_stack=True,backup=Computer('FP8'),
                      early_cutoff=True,continuation=powered_return)
    audit=assess_interruption(result)
    with args.output.open('x') as file:
        json.dump(result,file,allow_nan=False)
    print(audit)
    raise SystemExit(not (audit['scope_passed'] and result['continuation']['passed']))
