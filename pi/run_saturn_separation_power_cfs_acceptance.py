"""Original AS-512 native/cFS checks for estimated separation power circuits."""
import argparse
import copy
import json
from pathlib import Path
from run_saturn_propulsion_cfs_acceptance import run
from saturn_propulsion import bench_configuration


def configuration():
    result=bench_configuration()
    for name in ('SIC','SII'):
        result['stages'][name]['separation_power']=dict(
            circuits={str(i):dict(powered=True,failed=False,delay_s=.015+i*.005) for i in (1,2)},
            response=dict(threshold=.6,discharge_tau_s=.02,
                provenance='Documented engineering estimate: normalized firing energy and held selector contact; no flight-calibrated cartridge or bus values'))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime',type=Path,required=True)
    parser.add_argument('--build',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    results={}
    for name,change in [('nominal',{}),('sic-primary-failed',{'failed':True}),('sic-primary-unpowered',{'powered':False})]:
        config=configuration()
        config['stages']['SIC']['separation_power']['circuits']['1'].update(change)
        result=run(args.runtime,args.output/name,build=args.build,configuration=config)
        checks={}
        if result.get('passed'):
            plant=result['plant']
            for stage in ('SIC','SII'):
                power=plant['separation_power'][stage]
                checks[stage+'_released']=not plant['stages'][stage]['attached']
                checks[stage+'_energy_threshold']=any(c['fired_at'] is not None for c in power['channels'].values())
                checks[stage+'_single_release']=sum(e['kind']=='separated' and e['stage']==stage for e in plant['events'])==1
            if change:
                channels=plant['separation_power']['SIC']['channels']
                checks['primary_inhibited']=channels['1']['fired_at'] is None
                checks['backup_fired']=channels['2']['fired_at'] is not None
        passed=result.get('passed',False) and bool(checks) and all(checks.values())
        results[name]=dict(passed=passed,checks=checks,error=result.get('error'),diagnostics=result.get('diagnostics'))
        print(name, 'PASS' if passed else 'FAIL',flush=True)
    summary=dict(passed=all(r['passed'] for r in results.values()),cases=results,
                 scope='Original AS-512 selector-controlled lower-stage separation power; component parameters are engineering estimates',
                 package2_complete=False,flight_calibrated=False)
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    return 0 if summary['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
