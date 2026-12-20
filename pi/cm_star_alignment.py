"""Original Artemis P51 with synthetic sextant observations and optical pulses.

The sextant mounting transform and angle coding follow CSM_GEOMETRY.agc.
Zero IMU gimbal angles and catalog-consistent ideal sightings are bench inputs,
not reconstructed Apollo 17 observations or a calibrated optical servo.
"""
import argparse,json,math
from pathlib import Path
from p27_inputs import KEYS
from lm_star_alignment import STARS, assess
from navigation_initialization import run_native
from procedure_schedule import validate

ROOT=Path(__file__).resolve().parent


def optical_counts(star):
    # NB2NB1, CSM_GEOMETRY printed pages 305-306. At zero IMU gimbals,
    # the synthetic catalog/reference and navigation-base axes coincide.
    x,y,z=star
    optic=(.8431756920*x-.5376381241*z,y,.5376381241*x+.8431756920*z)
    shaft=math.atan2(optic[1],optic[0]);trunnion=math.acos(max(-1,min(1,optic[2])))
    # SXTLOGIC adds 3600 to the DP high word then multiplies by 1/4.
    # Invert exactly that coding, including the 19.775390625 degree offset.
    return [round((trunnion/(2*math.pi)*4-3600/16384)*32768)%32768,
            round(shaft/(2*math.pi)*32768)%32768]


def conditioned_stars():
    """Maximize sin(separation) within a declared 50-degree optical fixture.

    This geometry-only choice reduces two-star conditioning; it never reads
    flight trajectories. Earth occultation and real optics errors are absent
    from this synthetic fixture and remain mission-initialization requirements.
    """
    import re,itertools
    source=(ROOT/'original/programs/Artemis072/STAR_TABLES.agc').read_text()
    catalog={}
    for value,n,axis in re.findall(r'2DEC\s+([+\-]\.\d+) B-1\s*# STAR (\d+)\s+([XYZ])',source):
        catalog.setdefault(int(n),{})[axis]=float(value)
    if len(catalog)!=37 or any(set(v)!={'X','Y','Z'} for v in catalog.values()):raise ValueError('Complete Artemis catalog required')
    available=[]
    for n,a in sorted(catalog.items()):
        v=tuple(a[k] for k in 'XYZ')
        if .5376381241*v[0]+.8431756920*v[2]>=math.cos(math.radians(50)):available.append((n,v))
    if len(available)<2:raise ValueError('Insufficient fixture stars')
    pairs=sorted(itertools.combinations(available,2),key=lambda pair:1-sum(a*b for a,b in zip(pair[0][1],pair[1][1]))**2,reverse=True)
    for pair in pairs:
        try:procedure(pair)
        except ValueError:continue  # Retain the existing bounded optical transport.
        return pair
    raise ValueError('No conditioned pair within bounded optical transport')


def procedure(stars=None,sighting=None):
    events=[];checks=[];now=100
    def event(action,address,value):
        events.append(dict(at=now/50,computer='CM',action=action,address=address,value=value))
    def check_flag(value):
        checks.append(dict(at=now/50,computer='CM',path=['state','pgns_initialization','reference_matrix_valid'],equals=value))
    def keys(text):
        nonlocal now
        for key in text:
            event('input',0o32 if key=='P' else 0o15,0o57777 if key=='P' else KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(key,key)])
            now+=10;event('input',0o32 if key=='P' else 0o15,0o77777 if key=='P' else 0);now+=5
        now+=150
    check_flag(0);event('input',0o30,0o37777 & ~0o20400);now+=5500;check_flag(0)
    keys('RV37E51E');keys('P');counts=[0,0]
    for number,star in (STARS if stars is None else stars):
        target=optical_counts(star)
        if sighting is not None:
            # Solve the observation epoch and bounded slew duration together.
            # Never use a flight-program state estimate to synthesize a sighting.
            for _ in range(12):
                ticks=max(math.ceil(abs((a-b+16384)%32768-16384)/8) for a,b in zip(target,counts))
                observed=optical_counts(sighting(star,(now+ticks+50)/50))
                if observed==target:break
                target=observed
            else:raise ValueError('Optical slew/mark time did not converge')
        remaining=[(a-b+16384)%32768-16384 for a,b in zip(target,counts)]
        while any(remaining):
            for i in range(2):
                batch=max(-8,min(8,remaining[i]))
                if batch:event('optics_batch',0o35+i,batch);remaining[i]-=batch
            now+=1
        counts=target;now+=50
        event('input',0o16,0o40);now+=25;event('input',0o16,0);now+=25
        keys('P');keys(f'V21N71E{number:05o}E');keys('P');check_flag(0)
    now+=500;keys('P');check_flag(1);keys('V37E00E');check_flag(1)
    result=dict(name='Synthetic Artemis P51 sextant pulse acceptance',duration=now/50,events=events,checks=checks)
    validate(result);return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--native',action='store_true');a=p.parse_args()
    scenario=procedure();out=ROOT/'scenarios/cfs-cm-star-alignment.json';out.write_text(json.dumps(scenario,indent=2)+'\n')
    if a.native:
        r=run_native({'procedure':scenario});r['alignment_assessment']=assess(r,'CM') if r['passed'] else {'passed':False}
        r['passed']=r['passed'] and r['alignment_assessment']['passed'];out.with_suffix('.native.json').write_text(json.dumps(r,indent=2)+'\n')
        print('PASS' if r['passed'] else 'FAIL: '+r.get('error','Matrix comparison'));return 0 if r['passed'] else 1
    return 0
if __name__=='__main__':raise SystemExit(main())
