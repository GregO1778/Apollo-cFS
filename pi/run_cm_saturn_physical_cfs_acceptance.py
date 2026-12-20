"""Native/cFS comparison of original CMC-controlled physical APS bench."""
import argparse,json
from cm_saturn_physical_acceptance import run
from run_cm_saturn_receiver_cfs_acceptance import ReceiverComputer
from run_lm_reference_clock_cfs_acceptance import run as isolated
from run_cm_rendezvous_cfs_acceptance import register_word

def acceptance(lm):
    native=run();print('Native CMC physical bench complete',flush=True)
    actual=run(ReceiverComputer(lm.bridge,'CM'),lm.bridge)
    checks={k:native[k]==actual[k] for k in ('receiver','receiver_commands','rate_load','control_frames','vehicle','physical_checks','control_feedback')}
    for key in ('cycles','pc','a','l','q','eb','fb','channel12','dsky','pgns_initialization'):
        a,b=native['final'][key],actual['final'][key]
        if key in ('pc','a','l','q','eb','fb'):a,b=register_word(a),register_word(b)
        checks['final.'+key]=a==b
    return dict(passed=native['passed'] and actual['passed'] and all(checks.values()),comparisons=checks,native=native,cfs=actual,original_mission_handoff=False)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=isolated(a.runtime,a.output,acceptance,'cmc_physical',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'))));raise SystemExit(not r['passed'])
