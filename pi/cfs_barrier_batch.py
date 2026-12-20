"""Pipeline one independent step per paused computer, then confirm all four.

No protocol change, retries, shared-input delivery or skipped acknowledgements.
This is optional; serial stepping remains available for existing procedures.
"""
import copy,json
from cfs_vehicle import check_barrier,confirm_command
from original_cfs_client import TARGETS,encode

def step_all(bridge,sequence):
    if type(sequence) is not int or sequence<1 or sequence>2147483647:raise ValueError('Positive bounded next barrier required')
    if bridge.request is not None or bridge.failures:raise ValueError('Idle healthy command ownership required')
    check_barrier(bridge.states,sequence-1)
    before=copy.deepcopy(bridge.states)
    bridge.request=dict(computers=list(TARGETS),action='step_all',sequence=sequence,value=2)
    try:
        bridge.phase='step batch send'
        for name in TARGETS:
            bridge.commands.send(encode(name,'step',sequence,2));bridge.sent+=1
        bridge.phase='step batch bus acknowledgment'
        for _ in TARGETS:
            if json.loads(bridge.commands.recv(1024)).get('queued_on_bus') is not True:raise ValueError('Step not queued')
        bridge.wait(lambda:all(bridge.states[n]['command_count']>=before[n]['command_count']+1 for n in TARGETS))
        bridge.phase='step batch confirmation'
        for name in TARGETS:confirm_command(before[name],bridge.states[name],'step',sequence,2)
        check_barrier(bridge.states,sequence)
        bridge.confirmed+=len(TARGETS)
    except Exception as error:
        bridge._failure(error)
        raise
    finally:bridge.request=None;bridge.phase='idle'
