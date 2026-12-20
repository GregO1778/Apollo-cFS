"""Native powered-flight reference using the cFS integer 20 ms clock policy."""
import argparse,hashlib,json,math,sys
from pathlib import Path
APP=Path(__file__).resolve().parent
sys.path.insert(0,str(APP))
import original_runtime
from lm_powered_acceptance import run_ascent,run_descent,assess_ascent,assess_descent,evidence_identity
NativeComputer=original_runtime.Computer
class CfsClockComputer(NativeComputer):
    def advance(self,seconds,ceil_boundary=False):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 0<seconds<=10:
            raise ValueError('Positive bounded interval required')
        ticks=round(seconds/.02)
        if ticks<1 or abs(ticks*.02-seconds)>1e-8:raise ValueError('Integer 20 ms boundaries required')
        for _ in range(ticks):super().advance(.02,ceil_boundary=True)

def main():
    p=argparse.ArgumentParser();p.add_argument('phase',choices=('ascent','descent'));p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('New evidence file required')
    identity=evidence_identity();original_runtime.Computer=CfsClockComputer
    try:
        result=(run_ascent if a.phase=='ascent' else run_descent)(.02,lambda *x:print(*x,flush=True))
        result['acceptance']=(assess_ascent if a.phase=='ascent' else assess_descent)(result)
    except Exception as e:result=dict(acceptance=dict(passed=False,error_type=type(e).__name__,error=str(e)))
    finally:original_runtime.Computer=NativeComputer
    result.update(source_identity=identity,source_unchanged_during_run=identity==evidence_identity(),
        clock_policy='Exact integer 20 ms barriers with ceiling AGC cycles, matching cFS',
        clock_wrapper_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),historical_flight_validated=False)
    result['acceptance']['passed'] &= result['source_unchanged_during_run']
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result['acceptance']),flush=True)
    return 0 if result['acceptance']['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
