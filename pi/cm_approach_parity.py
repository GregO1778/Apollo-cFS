"""Strict flight parity with explicit native/cFS telemetry representation rules.

Native adds bench-description text, optics and PIPA memory samples not exposed
by CfsLmComputer.status. cFS adds a duplicate top-level CDU sample. Neither is
used to substitute for physical navigation/PGNS/output-history comparisons.
All common state fields, including channels outside CPU_FIELDS, remain exact.
"""
import copy
from run_cm_rendezvous_cfs_acceptance import register_word


def machine_state(state):
    result=copy.deepcopy(state)
    cdu=result['sensors']['cdu']
    if not isinstance(cdu,list) or len(cdu)!=3:raise ValueError('Three CDU counters required')
    if 'cdu' in result and result['cdu']!=cdu:raise ValueError('Inconsistent duplicate CDU telemetry')
    result.pop('cdu',None)
    result.pop('environment',None)
    result.pop('optics',None)
    result['sensors'].pop('pipa',None)
    for key in ('pc','a','l','q','eb','fb'):result[key]=register_word(result[key])
    return result


def compare_runs(native,actual):
    from run_cm_continuous_approach_cfs_acceptance import compare_runs as base_compare
    left=copy.deepcopy(native);right=copy.deepcopy(actual)
    for report in (left,right):
        maneuvers=[report['terminal_braking'],report['continuation']['records']['departure'],report['continuation']['records']['arrival_braking']]
        for maneuver in maneuvers:
            maneuver['original_cutoff_state']=machine_state(maneuver['original_cutoff_state'])
    comparisons=base_compare(left,right)
    for phase in ('burn_state','state'):
        comparisons['complete_machine.'+phase]=machine_state(native[phase])==machine_state(actual[phase])
    for phase in ('lm_initialization','active_lm'):
        a=native['continuation']['records'][phase];b=actual['continuation']['records'][phase]
        comparisons['complete_machine.'+phase]=machine_state(a['state'])==machine_state(b['state'])
    a=native['continuation']['records']['lm_initialization'];b=actual['continuation']['records']['lm_initialization']
    comparisons['lm_initialization.source_sha256']=bool(a.get('source_sha256')) and a['source_sha256']==b.get('source_sha256')
    return comparisons
