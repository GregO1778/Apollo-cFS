"""Original AS-512 outputs into one coupled propulsion/rotation/staging plant.

Synthetic integration fixture. Only propulsion interrupts feed back here;
resolver/accelerometer flight navigation, APS and historical flight are unverified.
"""
import argparse,hashlib,json,tempfile
from pathlib import Path
from original_runtime import Computer,library_path
from saturn_flight import SaturnFlight
from iu_command_receiver import reset_strobe
from lvda_attitude_commands import CONTROL_PORTS
from saturn_flight_fixture import configuration
from saturn_sequence_acceptance import write_profile,STAGE_MASK


def integrate(plant,seconds):
    while seconds>plant.seconds:plant.advance(min(seconds,plant.seconds+.02))


def boundary(plant,frames,events,cycles):
    ordered=[(f['cycle'],0,i,f) for i,f in enumerate(frames)]+[(e['cycle'],1,i,e) for i,e in enumerate(events)]
    for cycle,kind,_,value in sorted(ordered):
        if cycle>cycles or cycle*168/2048000<plant.seconds-1e-8:raise ValueError('Output outside integrated boundary')
        if kind or value.get('address') in CONTROL_PORTS or plant.command_receiver and reset_strobe(value):integrate(plant,cycle*168/2048000)
        if kind:plant.consume_selector(value)
        else:plant.consume(value)
    integrate(plant,cycles*168/2048000)
    return plant.drain_inputs()


def native(duration=800,vehicle_config=None):
    c=Computer('AS512');plant=SaturnFlight(configuration() if vehicle_config is None else vehicle_config)
    if plant.pad is None:plant.ground_ignite()
    digest=hashlib.sha256();count=0;events=[];feedback=[];samples=[]
    with tempfile.TemporaryDirectory(prefix='apollo-integrated-saturn-') as tmp:
        path=Path(tmp)/'vehicle.tsv';profile=write_profile(path)
        if c.lib.cpu_load(str(path.with_suffix('')).encode()):raise ValueError('Original load failed')
        for command in (dict(command='selector_enable',powered_stage_mask=STAGE_MASK),dict(command='wire_enable'),dict(command='interrupt_enable')):c.command(command)
        for step in range(round(duration/.02)):
            if step==900:c.lib.cpu_input_bit(0o57,25,1)
            c.advance(.02,ceil_boundary=True)
            frames=c.command(dict(command='wire_drain'))['frames'];rows=c.command(dict(command='selector_drain'))['events'];events.extend(rows)
            for f in frames:digest.update(json.dumps(f,sort_keys=True,separators=(',',':')).encode());count+=1
            inputs=boundary(plant,frames,rows,c.lib.cpu_cycles())
            for item in inputs:
                if item.get('command')=='input':c.command(dict(command='input',channel=item['port'],value=item['value']))
                elif item.get('command')=='input_bit':c.command(dict(command='input_bit',channel=item['port'],bit=item['bit'],level=item['level']))
                else:c.command(dict(command='interrupt_source',bit=item['bit'],level=item['level']))
                feedback.append(item)
            if step%5000==4999:
                samples.append(dict(seconds=plant.seconds,position_m=plant.position[:],mass_kg=plant.properties['mass'],rate=plant.body.rate[:]))
                print('Integrated',round(plant.seconds),'seconds',flush=True)
        snapshot=plant.snapshot();state=c.status()
        if state['failure']:raise ValueError('Original LVDC fault')
        if plant.ladder.clamped:raise ValueError('Original LVDC clamped attitude commands; flight acceptance failed')
        if duration>=800 and [b.name for b in plant.bodies if b.name in ('SIC','SII_AFT','SII')]!=['SIC','SII_AFT','SII']:raise ValueError('Original program did not complete three modeled releases')
        if duration>=800 and plant.propulsion.jettison and not plant.propulsion.jettison.released:raise ValueError('Original program did not release configured ullage package')
        return dict(passed=True,duration=duration,profile=profile,wire_count=count,wire_sha256=digest.hexdigest(),events=events,feedback=feedback,
                    samples=samples,plant=snapshot,state=state,configuration=plant.config,full_saturn_flight_validated=False,
                    scope='Original ladder/selector outputs and propulsion feedback; synthetic coupled mechanics, no flight navigation feedback')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seconds',type=float,default=800);p.add_argument('--output',type=Path,required=True);p.add_argument('--vehicle-config',type=Path)
    a=p.parse_args();r=native(a.seconds,json.loads(a.vehicle_config.read_text()) if a.vehicle_config else None);a.output.write_text(json.dumps(r,indent=2)+'\n');print('PASS:',r['wire_count'],'frames;',len(r['events']),'selectors')
