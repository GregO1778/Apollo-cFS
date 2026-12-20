"""Exercise geometry delivery through the real LM radar gate in the fleet."""
import json
from pathlib import Path
from original_fleet import OriginalFleet

def main():
    fleet=OriginalFleet()
    report={'passed':False,'full_mission_validated':False,
            'scope':'automatic ideal echoes; radar activity request externally triggered'}
    try:
        fleet.command({'command':'load'})
        fleet.command({'command':'connect_vehicle'})
        before=fleet.command({'command':'step','seconds':2})
        fleet.command({'command':'schedule','program':'Luminary210','at':2,
                       'input':{'command':'input','channel':0o13,'value':0o17}})
        after=fleet.command({'command':'step','seconds':.12})
        lm=after['computers']['Luminary210']['radar']
        assert lm['requests']>before['computers']['Luminary210']['radar']['requests']
        assert lm['misses']==0 and lm['selection']==7
        samples=after['vehicle']['radar']['last_samples']
        latest=next(s for s in samples if s['selection']==7)
        # Six slices of free fall change range by less than one high-scale count.
        assert abs(lm['word']-latest['word'])<=1 and latest['good']
        assert after['computers']['Artemis072']['radar']['requests']==0
        report.update(passed=True,seconds=after['seconds'],lm_radar=lm,
                      geometry_samples=samples,cm_radar=after['computers']['Artemis072']['radar'])
    except Exception as exc:report['error']=str(exc)
    finally:fleet.close()
    (Path(__file__).parent/'validation/automatic-radar.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report));return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
