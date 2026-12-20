"""Correlate measured actuator events with the verified first ascent selector stream."""
import json
from pathlib import Path
from saturn_sequence_acceptance import STAGES
from audit_connected_staging import check


def timeline(directory):
    directory = Path(directory)
    report = check(directory)
    r = json.loads((directory/'plant.json').read_bytes())
    plant = r.get('plant',r.get('after'))
    p = json.loads((directory/'vehicle.json').read_bytes())['propulsion']
    changes = plant['propulsion']['events']
    result = []
    def command(stage, ports):
        match = next(v for v in r['events'] if STAGES[v['stage_mask']]==stage and v['address'] in ports)
        return dict(stage=stage, sequence=match['sequence'], address_octal=format(match['address'],'03o'),
                    cycle=match['cycle'], seconds=match['cycle']*168/2048000)

    def require(cmd, name, time, delay):
        if not abs(time-cmd['seconds']-delay)<1e-7:
            raise ValueError(name+' timing mismatch')
        result.append(dict(command=cmd,event=name,seconds=time,configured_delay_s=delay))

    def unique(stage,kind):
        time, = [x['seconds'] for x in changes if x['kind']==kind and x['stage']==stage]
        return time

    for stage, ports in [('SII',(0o34,0o7)),('SIVB',(0o23,))]:
        start = command(stage,ports)
        require(start,'engine_start',unique(stage,'engine_start'),0.)
        require(start,'ignition_valve_open',unique(stage,'ignition_valve_open'),
                p['stages'][stage]['ignition_delay_s'])
    pack = command('SIVB',(0o32,))
    delay = p['ullage_jettison']['release_delay_s']
    require(pack,'ullage_package_released',unique('SIVB','ullage_package_released'),delay)
    release, = [x['seconds'] for x in plant['releases'] if x['name']=='SIVB_ULLAGE_PACK']
    require(pack,'detached_ullage_body',release,delay)
    cutoff = command('SIVB',(0o115,0o54))
    off = unique('SIVB','engine_out')
    enable = command('IU',(0o31,))
    contact, = [x['seconds'] for x in plant['cm_control']['events'] if x['address']==0o31 and x['iu_enabled']]
    if not cutoff['seconds'] <= off <= contact:
        raise ValueError('Missing cutoff before takeover enable')
    require(enable,'iu_control_enable',contact,0.)
    report.update(responses=result,cutoff_command=cutoff,engine_out_s=off,
                  cutoff_to_engine_out_s=off-cutoff['seconds'])
    return report

