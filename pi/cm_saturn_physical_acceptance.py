"""Original CMC commands driving a finite-fuel Saturn APS bench vehicle.

Initial staging and IU enable are explicit test-stand stimuli. This is not
an integrated launch or an original LVDC-to-CMC mission handoff.
"""
from cm_saturn_receiver_acceptance import execute
from cm_saturn_control import estimate
from saturn_flight import SaturnFlight
from test_saturn_aps import configuration

def run(c=None,bridge=None):
    cfg=configuration();cfg['cm_control']=estimate();cfg['cm_control']['crew_cmc']=True
    cfg['aps_control']['on_threshold_rad']=.001;cfg['aps_control']['off_threshold_rad']=.0005
    p=SaturnFlight(cfg);p.propulsion.stages['SIC']['separation_due']=.005;p.propulsion.stages['SII']['separation_due']=.01
    p.consume_selector(dict(sequence=1,cycle=0,stage_mask=0o40000000,address=0o31))
    from original_runtime import Computer
    c=c or Computer('Artemis072')
    lvdc=Computer('AS512') if bridge is None else None
    feedback=[]
    def deliver(rows):
        if lvdc:lvdc.advance(.02,ceil_boundary=True)
        for row in rows:
            if row.get('command')!='input_bit':raise ValueError('Unexpected bench interrupt; explicit handler required')
            if lvdc:
                lvdc.command(dict(command='input_bit',channel=row['port'],bit=row['bit'],level=row['level']))
                word=lvdc.command(dict(command='input_read',channel=row['port']))['value']
            else:
                bridge.command('LVDC','input_bit',row['port']|(row['bit']<<9),row['level'])
                word=bridge.command('LVDC','input_read',row['port'])['input_read']
            if bool(word&(1<<row['bit']))!=bool(row['level']):raise ValueError('LVDC did not receive CMC control contact')
            feedback.append(dict(**row,readback_level=(word>>row['bit'])&1))
    result=execute(c,p,deliver)
    result['physical_checks']=dict(aps_impulse=p.propulsion.ullage.burned>0,body_response=any(abs(v)>1e-8 for v in p.body.rate),cmc_selected=p.cm_control.source=='CMC',mass_conservation=abs(p.properties['mass']-p.propulsion.mass)<1e-8,healthy=p.fault is None)
    p.cm_control.config['crew_cmc']=False;c.advance(.1,ceil_boundary=True)
    result['physical_checks']['lvdc_return']=p.cm_control.source=='LVDC' and [e['level'] for e in feedback]==[0,1,0]
    result['vehicle']=p.snapshot();result['control_feedback']=feedback
    result['passed'] &= all(result['physical_checks'].values())
    result['original_mission_handoff']=False
    return result
