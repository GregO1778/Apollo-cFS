"""Exercise the ladder decoder using unchanged original AS-512 instructions."""
import argparse,hashlib,json
from pathlib import Path
from original_runtime import Computer,library_path
from original.telemetry import signed_word
from saturn_sequence_acceptance import write_profile,STAGE_MASK,FOLDER
from lvda_attitude_commands import AttitudeCommands,PORTS


def run(output):
    output=Path(output).resolve()
    if output.exists() or output.with_suffix('.tsv').exists():
        raise ValueError('Use a new evidence filename; existing runs are preserved')
    output.parent.mkdir(parents=True,exist_ok=True)
    app=Path(__file__).resolve().parent
    files=[Path(__file__),app/'lvda_attitude_commands.py',app/'saturn_sequence_acceptance.py',
           app/'original/lvdc_host.c',app/'original/telemetry.py',library_path('lvdc'),
           FOLDER/'MINOR_LOOP.lvdc',FOLDER/'GFP_DATA_PACK.lvdc',FOLDER/'LVDC-AS512.tsv']
    def identities():return {str(p.relative_to(app)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    identity=identities()
    profile=write_profile(output.with_suffix('.tsv'))
    computer=Computer('AS512');interface=AttitudeCommands();commands=[]
    if computer.lib.cpu_load(str(output.with_suffix('')).encode()):raise ValueError('AS-512 load failed')
    computer.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK))
    computer.command(dict(command='wire_enable'))
    for step in range(1500):
        if step==900:computer.lib.cpu_input_bit(0o57,25,1)
        computer.advance(.02,ceil_boundary=True)
        computer.command(dict(command='selector_drain'))
        for frame in computer.command(dict(command='wire_drain'))['frames']:
            axis=interface.consume(frame)
            if axis=='clamp':raise ValueError('Original PIO172 clamp: healthy ladder acceptance failed')
            if axis:commands.append(dict(**frame,axis=axis,radians=interface.channels[axis]['radians']))
    # V.ROL/V.PIT/V.YAW from the original symbol table, module 2 sector 16.
    # +1 is the signed command before conversion; +2 is the actual ladder word.
    checks={}
    for axis,address in (('roll',0o24),('pitch',0o16),('yaw',0o21)):
        signed=signed_word(computer.lib.cpu_memory(2*48+0o16*3+2,address+1))
        formatted=computer.lib.cpu_memory(2*48+0o16*3+2,address+2)
        expected=abs(signed)+(256 if signed<0 else 0)
        actual=interface.channels[axis]
        checks[axis]=dict(signed_command=signed,formatted_word=formatted,last_output=actual['word'],
                          passed=actual['received'] and formatted==expected==actual['word'])
    state=computer.status();unchanged=identity==identities()
    result=dict(passed=all(x['passed'] for x in checks.values()) and unchanged and state['failure']==0,
                source_identity=identity,source_unchanged_during_run=unchanged,profile=profile,
                checks=checks,interface=interface.snapshot(),commands=commands,
                computer=state,scope='Original-program digital ladder output and decoding; synthetic ground liftoff input',
                full_launch_validated=False,flight_control_closed_loop_verified=False)
    output.write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    r=run(a.output);print(json.dumps(dict(passed=r['passed'],commands=len(r['commands']),checks=r['checks']),indent=2))
    raise SystemExit(0 if r['passed'] else 1)
