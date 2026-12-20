"""Record a connected original-engine coast test; not full mission validation."""
import json
from pathlib import Path
from original_fleet import OriginalFleet

def main():
    fleet=OriginalFleet();trace=[]
    try:
        fleet.command({'command':'load'});fleet.command({'command':'connect_vehicle'})
        for _ in range(10):
            s=fleet.command({'command':'step','seconds':1})
            trace.append({'seconds':s['seconds'],'vehicle':s['vehicle'],
                          'computers':{n:{k:v for k,v in c.items() if k in ('cycles','seconds','failure','input_ports')} for n,c in s['computers'].items()}})
        assert s['fault'] is None
        assert s['vehicle']['pipa_pulses']==[0]*3
        assert s['vehicle']['asa_pulses']==[320000]*3
        assert s['vehicle']['fuel_kg']==2000
        assert s['vehicle']['altitude_m']<10000
        dv=[fleet.sessions['FP8'].command({'command':'memory','address':0o350+i})['value'] for i in range(3)]
        assert dv==[0,0,0], 'Original FP8 did not cancel the nominal ASA bias'
        result={'component_validation_passed':True,'full_mission_validated':False,
                'scenario':'Ten-second fixed-axis unpowered lunar coast with original computers',
                'fp8_body_delta_velocity_words':dv,'trace':trace}
        dest=Path(__file__).parent/'validation/lunar-environment-coast.json'
        dest.write_text(json.dumps(result,indent=2)+'\n')
        print('Connected coast passed; final altitude',s['vehicle']['altitude_m'],'FP8 delta-v words',dv)
    finally:fleet.close()

if __name__=='__main__':main()
