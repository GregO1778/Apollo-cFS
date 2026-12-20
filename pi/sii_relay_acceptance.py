"""Check normal TB4 relay delivery separately from alternate TB4A cutoff.

GFP_DATA_PACK lines 6920 and 8258: normal TB4 uses SII/063; SII/104
belongs to alternate TB4A. Requiring 104 in the nominal trace is incorrect.
The alternate contact still requires independent component/fault testing.
"""
from sii_engine_relays import COMMANDS

def assess(execution):
    rows=execution['plant']['propulsion']['engine_relays']['SII']['events']
    actual=[(r['seconds'],r['address']) for r in rows if 'address' in r]
    original=[(e['cycle']*168/2048000,e['address']) for e in execution['events'] if e['stage_mask']==0o4000000 and e['address'] in COMMANDS]
    addresses={a for _,a in actual}
    checks=dict(normal_start_ready_cutoff=all(a in addresses for a in (0o34,0o7,0o156,0o14,0o43,0o6,0o63)),
                every_emitted_relay_command_delivered=len(actual)==len(original) and all(a[1]==b[1] and abs(a[0]-b[0])<1e-8 for a,b in zip(actual,original)))
    return dict(passed=all(checks.values()),checks=checks,alternate_cutoff_observed=0o104 in addresses,scope='Normal TB4 execution; alternate TB4A relay qualification remains separate')
