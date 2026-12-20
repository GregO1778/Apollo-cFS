"""Compare a one-second cFS vehicle run with native execution, then test step replay."""
import json
from pathlib import Path
from cfs_vehicle import Bridge
from original_fleet import OriginalFleet

def main():
    root=Path(__file__).parent/'validation'
    report={'passed':False,'full_mission_validated':False}
    fleet=OriginalFleet();bridge=None
    try:
        recorded=json.loads((root/'cfs-vehicle.json').read_text())
        assert recorded['completed'] and recorded['all_computers_paused']
        assert len(recorded['trace'])==50
        fleet.command({'command':'load'});fleet.command({'command':'connect_vehicle'})
        native=fleet.command({'command':'step','seconds':1})
        vehicle=recorded['vehicle']
        for field in ('position_m','velocity_m_s','fuel_kg','pipa_pulses','asa_pulses'):
            assert vehicle[field]==native['vehicle'][field],field
        mapping={'LM':'Luminary210','CM':'Artemis072','AGS':'FP8','LVDC':'AS512'}
        for name,program in mapping.items():
            remote=recorded['computers'][name]['state'];local=native['computers'][program]
            if name=='AGS':local={**local,'discrete_inputs':local['input_ports'][4],'acceleration_inputs':local['input_ports'][12:15]}
            for key,value in remote.items():assert value==local[key],(name,key)
        bridge=Bridge();bridge.wait(lambda:len(bridge.states)==4)
        before=bridge.states['LM'];sequence=before['step_sequence']
        after=bridge.command('LM','step',sequence,2)
        assert before['cycles']==after['cycles'] and before['state']==after['state']
        rejected_before=after['rejected_commands']
        try:bridge.command('LM','step',sequence+2,2)
        except ValueError as exc:assert 'rejected' in str(exc)
        else:raise AssertionError('Out-of-order step was accepted')
        assert bridge.states['LM']['rejected_commands']==rejected_before+1
        assert bridge.states['LM']['cycles']==before['cycles']
        report.update(passed=True,native_cfs_state_parity=True,duplicate_step_did_not_advance=True,
                      skipped_sequence_rejected=True,vehicle=vehicle)
    except Exception as exc:report['error']=str(exc)
    finally:
        fleet.close()
        if bridge:bridge.close()
    (root/'cfs-vehicle-validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report));return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
