"""Declared EDS redundancy/failure cases for initialized original FP8 flights.

Grouped actuator faults are deterministic engineering injections. They do not
represent individual cartridge physics or flight failure probabilities.
"""
import copy
ACTIONS=('structural_release','deadface','cable_cut')
CASES={
 'eds-A-unpowered':dict(unpowered=('A',),failures={}),
 'eds-B-unpowered':dict(unpowered=('B',),failures={}),
 'eds-both-unpowered':dict(unpowered=('A','B'),failures={}),
 'eds-A-cut-failed':dict(unpowered=(),failures={'A':('cable_cut',)}),
 'eds-both-structure-failed':dict(unpowered=(),failures={'A':('structural_release',),'B':('structural_release',)}),
 'eds-both-cut-failed':dict(unpowered=(),failures={'A':('cable_cut',),'B':('cable_cut',)}),
 'eds-both-deadface-failed':dict(unpowered=(),failures={'A':('deadface',),'B':('deadface',)}),
 'eds-cross-channel-redundancy':dict(unpowered=(),failures={'A':('structural_release',),'B':('cable_cut',)})}

def outcomes(channels):
 """Independent Boolean requirements, not sequencer execution or passed flags."""
 available={action:[n for n,c in channels.items() if c['powered'] and not c.get('failures',{}).get(action,False)] for action in ACTIONS}
 release=bool(available['structural_release'] and available['cable_cut'])
 return dict(released=release,deadfaced=bool(available['deadface']),descent_disconnected=release or bool(available['deadface']),earliest_release_delay_s=min((channels[n]['k3_delay_s']+channels[n]['k4_delay_s'] for n in available['cable_cut']),default=None) if release else None)

def configure(config,case):
 if case not in CASES:raise ValueError('Known EDS fault case required')
 c=copy.deepcopy(config);definition=CASES[case]
 for name,channel in c['staging_sequence']['channels'].items():
  channel['powered']=name not in definition['unpowered']
  channel['failures']={action:action in definition['failures'].get(name,()) for action in ACTIONS}
 c['staging_sequence']['provenance']+='; deterministic grouped EDS fault injection '+case
 return c
