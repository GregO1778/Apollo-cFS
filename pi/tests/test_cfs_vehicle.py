import copy
import math
import unittest
from cfs_vehicle import confirm_command, check_barrier, run
from original_cfs_client import ACTIONS
from validate_original_cfs import RATES

class CfsVehicleTests(unittest.TestCase):
    def test_applied_command_requires_matching_payload_and_no_rejection(self):
        before={'command_count':10,'rejected_commands':0}
        after=dict(command_count=11,rejected_commands=0,last_operation=ACTIONS['step'],last_address=3,last_value=2)
        confirm_command(before,after,'step',3,2)
        for key,value in [('command_count',12),('rejected_commands',1),('last_operation',0),('last_address',4),('last_value',1)]:
            changed={**after,key:value}
            with self.assertRaises(ValueError):confirm_command(before,changed,'step',3,2)

    def test_barrier_checks_every_computer_and_overshoot(self):
        states={name:dict(computer=name,cycles=math.ceil(rate/50),scheduler_ticks=1,paused=1,fault=0,
                         step_sequence=1,state={'cycles':math.ceil(rate/50)}) for name,rate in RATES.items()}
        check_barrier(states,1)
        for name in states:
            changed=copy.deepcopy(states);changed[name]['step_sequence']=0
            with self.assertRaises(ValueError):check_barrier(changed,1)
        changed=copy.deepcopy(states);changed['LM']['paused']=0
        with self.assertRaises(ValueError):check_barrier(changed,1)
        changed=copy.deepcopy(states);changed['LM']['cycles']+=1000;changed['LM']['state']['cycles']+=1000
        with self.assertRaises(ValueError):check_barrier(changed,1)

    def test_invalid_duration_rejected_before_connecting(self):
        for value in (0,-1,.001,61,True,float('nan'),float('inf')):
            with self.assertRaises(ValueError):run(value)
