"""AS-512 coupled to a synthetic-parameter propulsion component plant."""
import argparse,json,tempfile
from pathlib import Path
from original_runtime import Computer
from saturn_propulsion import SaturnPropulsion,bench_configuration
from saturn_sequence_acceptance import write_profile,STAGE_MASK,FIELDS,verify


def advance_to(plant,seconds):
    while seconds-plant.seconds>.020000001:
        plant.advance(plant.seconds+.02)
    plant.advance(seconds)


def boundary(plant,events,cycles):
    for event in events:
        advance_to(plant,event['cycle']*168/2048000)
        plant.consume(event)
    advance_to(plant,cycles*168/2048000)
    inputs=plant.drain_inputs()
    for item in inputs:
        item['delivered_cycle']=cycles
        if not 0 <= cycles*168/2048000-item['seconds'] <= .021:
            raise ValueError('Feedback exceeds one coupling boundary')
    return inputs


def native(configuration=None, translation=None):
    configuration=configuration or bench_configuration()
    if translation is None:
        plant=SaturnPropulsion(configuration)
    else:
        from saturn_translation import SaturnTranslation
        plant=SaturnTranslation(configuration,translation)
    plant.ground_ignite()
    c=Computer('AS512');events=[];feedback=[]
    with tempfile.TemporaryDirectory(prefix='apollo-saturn-plant-') as directory:
        base=Path(directory)/'plant';profile=write_profile(base.with_suffix('.tsv'))
        if c.lib.cpu_load(str(base).encode()):raise ValueError('Original program load failed')
        c.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK))
        c.command(dict(command='interrupt_enable'))
        for step in range(40000):
            # External ground liftoff test condition only. No scheduled engine-out inputs.
            if step==900:c.lib.cpu_input_bit(0o57,25,1)
            c.advance(.02,ceil_boundary=True)
            rows=c.command(dict(command='selector_drain'))['events'];events.extend(rows)
            for item in boundary(plant,rows,c.lib.cpu_cycles()):
                if item['port']!=0o137:raise ValueError('Unexpected propulsion interrupt port')
                c.command(dict(command='interrupt_source',bit=item['bit'],level=item['level']));feedback.append(item)
        state=c.status();milestones=verify(events,state)
        snapshot=plant.snapshot()
        if snapshot['stages']['SIC']['attached'] or snapshot['stages']['SII']['attached']:
            raise ValueError('Original program did not separate both lower stages')
        if not all(s['starts'] for s in snapshot['stages'].values()):raise ValueError('Missing original ignition')
        if configuration.get('ullage_jettison') and not snapshot['ullage_jettison']['released']:raise ValueError('Original program did not release configured ullage package')
        return dict(passed=True,profile=profile,configuration=configuration,events=events,feedback=feedback,
            state={k:state[k] for k in FIELDS},interrupt_lines=state['interrupt_lines'],plant=snapshot,milestones=milestones,
            full_launch_validated=False,flight_calibration_verified=False,
            limitation='Synthetic parameters and ground liftoff; no attitude control, aerodynamic or complete circuit model')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    r=native();a.output.write_text(json.dumps(r,indent=2)+'\n');print('PASS:',len(r['events']),'original commands;',r['feedback'])
