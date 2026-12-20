"""Integrated original AS-512 staging with estimated aft and tower firing supplies."""
import argparse,copy,json
from pathlib import Path
from saturn_flight_fixture import configuration
from run_saturn_separation_power_cfs_acceptance import configuration as powered
from run_saturn_flight_cfs_acceptance import run

def main(runtime,build,output):
    c=configuration();p=powered();c['propulsion']=p
    for point in (4,6):
        c['fcc']['banks'][str(point)]=copy.deepcopy(c['fcc']['banks']['3'])
        c['selector_banks'][point]=str(point)
    for stage in p['stages'].values():stage['engine_power']=dict(powered=True,failed=False,provenance='Estimated healthy aggregate feed/ignition supply')
    p['aft_interstage_power']=copy.deepcopy(p['stages']['SIC']['separation_power'])
    p['aft_interstage_power']['circuits']['1']['failed']=True
    c['tower']=dict(mass_kg=10.,release_delay_s=.05,automatic_crew_after_aft_release_s=5.,
        firing_power=copy.deepcopy(p['stages']['SIC']['separation_power']),provenance='Synthetic tower and estimated crew/firing supplies; no flight calibration')
    c['geometry']['TOWER']=copy.deepcopy(c['geometry']['payload'])
    c['releases']['TOWER']=dict(retained_impulse_body_ns=[-1.,0,0],application_point_body_m=[12.,0,0])
    r=run(runtime,build,output,800,c);out=Path(output);checks={}
    if (out/'cfs.json').exists():
        v=json.loads((out/'cfs.json').read_text())['plant'];p=v['propulsion']
        checks=dict(aft_released=p['aft_interstage_released'],tower_released=v['tower']['released'],
                    failed_primary=p['aft_interstage_power']['channels']['1']['fired_at'] is None,
                    backup_fired=p['aft_interstage_power']['channels']['2']['fired_at'] is not None,
                    tower_energy=v['tower_firing_power']['channels']['1']['fired_at'] is not None,
                    four_released_bodies=len(v['released_bodies'])==4,
                    single_tower_release=sum(e['kind']=='tower_released' for e in p['events'])==1)
    r['interface_checks']=checks;r['passed'] &= bool(checks) and all(checks.values())
    (out/'interfaces-summary.json').write_text(json.dumps(r,indent=2)+'\n');return r
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(dict(passed=r['passed'])));raise SystemExit(not r['passed'])
