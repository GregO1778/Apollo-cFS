"""Drive original V40 N20 and observe automatic AGS zero delivery; GPL-2.0-or-later."""
import json
from pathlib import Path
from original_fleet import OriginalFleet

ROOT=Path(__file__).resolve().parent

def run():
    fleet=OriginalFleet()
    try:
        fleet.command({'command':'load'})
        fleet.command({'command':'connect_navigation'})
        procedure=json.loads((ROOT/'scenarios/cfs-cdu-zero.json').read_text())
        for e in procedure['events']:
            lm=e['computer']=='LM'
            command=({'command':'input','channel':e['address'],'value':e['value']} if lm else
                {'command':'ags_signal','signal':('theta','phi','psi')[e['address']],'value':e['value']})
            fleet.command({'command':'schedule','program':'Luminary210' if lm else 'FP8','at':e['at'],'input':command})
        before=fleet.command({'command':'step','seconds':1})
        after=fleet.command({'command':'step','seconds':4})
        initial=before['computers']['FP8']['input_ports'][:3]
        final=after['computers']['FP8']['input_ports'][:3]
        passed=initial==[168]*3 and final==[0]*3 and after['cdu_zero']['assertions_delivered']==1
        return {'passed':passed,'angles_before':initial,'angles_after':final,'cdu_zero':after['cdu_zero'],
                'channel12_after':after['computers']['Luminary210']['channel12'],
                'full_navigation_initialization_validated':False,'full_mission_validated':False}
    finally:fleet.close()

if __name__=='__main__':
    report=run()
    (ROOT/'validation/native-cdu-zero.json').write_text(json.dumps(report,indent=2)+'\n')
    print('PASS: original V40 N20 reset the three AGS angle counters' if report['passed'] else 'FAIL')
    raise SystemExit(0 if report['passed'] else 1)
