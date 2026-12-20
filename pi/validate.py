"""Run repeatable native tests and write a nominal mission trace."""
from pathlib import Path
import csv
import hashlib
import json
import platform
import subprocess
import sys
from flight import Flight,ROOT

def main():
    dest=ROOT/'validation';dest.mkdir(exist_ok=True)
    test=subprocess.run([sys.executable,'-m','unittest','discover','-s','tests','-v'],cwd=ROOT,capture_output=True,text=True)
    (dest/'test-results.txt').write_text(test.stdout+test.stderr,encoding='utf-8')
    if test.returncode:
        print(test.stdout+test.stderr);return test.returncode
    f=Flight();f.command('program',63);phases=[]
    with (dest/'nominal-descent.csv').open('w',newline='') as stream:
        w=csv.writer(stream);w.writerow(['time_s','program','x_m','y_m','altitude_m','vertical_m_s','throttle_pct','fuel_kg'])
        for _ in range(1800):
            f.tick(10);s=f.snapshot()
            if not phases or phases[-1]['program']!=s['program']:phases.append({'program':s['program'],'time':s['time']})
            w.writerow([s['time'],s['program'],*s['position'],s['velocity'][2],s['throttle'],s['fuel']])
            if s['contact']:break
        else:raise RuntimeError('Nominal descent did not reach contact')
    result={'native_tests':'PASS','original_computer_tests':'PASS','platform':platform.platform(),'python':platform.python_version(),
            'phases':phases,'touchdown_vertical_m_s':s['touchdown_v'],'touchdown_horizontal_m_s':s['touchdown_horizontal'],
            'contact_time_s':s['time'],'remaining_fuel_kg':s['fuel'],'crashed':bool(s['crashed']),
            'full_nasa_cfs_runtime_tested':False,
            'original_vehicle_mission_validated':False,
            'recorded_original_cfs_runtime_evidence': 'original-cfs-runtime-results.json' if (dest/'original-cfs-runtime-results.json').exists() else None,
            'original_agc_ags_images':json.loads((ROOT/'original/assembly-validation.json').read_text()),
            'original_lvdc_image':json.loads((ROOT/'original/programs/AS512/image-validation.json').read_text()),
            'core_sha256':hashlib.sha256((ROOT/'core/apollo.c').read_bytes()).hexdigest()}
    (dest/'results.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2));return 0

if __name__=='__main__':raise SystemExit(main())
