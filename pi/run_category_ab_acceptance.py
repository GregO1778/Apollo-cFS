"""Reproduce Category A/B software closure; does not qualify spacecraft physics."""
import argparse
import hashlib
import json
import platform
import re
import subprocess
import sys
from pathlib import Path

RUNNERS=(
    ("interfaces","run_ab_interfaces_cfs_acceptance.py"),
    ("initialization","run_navigation_cfs_acceptance.py"),
    ("transfer","run_v47_cfs_acceptance.py"),
    ("receiver","run_receiver_cfs_acceptance.py"),
    ("dsky","run_dsky_cfs_acceptance.py"),
    ("deda","run_deda_cfs_acceptance.py"),
    ("asa_gyro","run_asa_gyro_cfs_acceptance.py"),
    ("recovery","run_recovery_cfs_acceptance.py"),
    ("checkpoint","run_checkpoint_cfs_acceptance.py"),
)
REQUIREMENTS={
    "A1":["initialization"], "A2":["regressions","initialization"],
    "A3":["interfaces","transfer"], "A4":["transfer","receiver"],
    "A5":["receiver","recovery","checkpoint","regressions"],
    "B1":["interfaces","regressions"], "B2":["interfaces","asa_gyro","regressions"],
    "B3":["dsky","deda","regressions"], "B4":["interfaces","regressions"],
}

def execute(runtime,output):
    root=Path(__file__).resolve().parent
    runtime=Path(runtime).resolve()
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    report=dict(passed=False,scope="User-approved verified original-engine software behavior",
        physical_calibration_validated=False,historical_flight_validated=False,
        platform=platform.platform(),cases={},requirements={})
    try:
        vendor=root/"original/vendor"
        provenance=json.loads((vendor/"UPSTREAM.json").read_text())
        for name,digest in provenance["sha256"].items():
            if hashlib.sha256((vendor/name).read_bytes()).hexdigest()!=digest:
                raise ValueError("Upstream source changed: "+name)
        report["upstream_hashes_verified"]=len(provenance["sha256"])
        report["python_sha256"]={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(root.glob("*.py"))}
        files=[runtime/"core-cpu1",*[runtime/"cf"/(name+".so") for name in ("orig_lm","orig_cm","orig_ags","orig_lvdc","orig_io")]]
        report["runtime_sha256"]={str(f.relative_to(runtime)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
        with (output/"native-build.log").open("w") as log:
            for builder in ("build.py","build_electrical.py"):
                subprocess.run([sys.executable,str(root/builder)],cwd=root,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=300)
        with (output/"regressions.log").open("w") as log:
            child=subprocess.run([sys.executable,"-m","unittest","discover","-s","tests","-p","test_*.py"],
                cwd=root,stdout=log,stderr=subprocess.STDOUT,timeout=1800)
        matches=re.findall(r"Ran (\d+) tests", (output/"regressions.log").read_text(errors="replace"))
        count=int(matches[-1]) if matches else 0
        report["cases"]["regressions"]={"passed":child.returncode==0 and count>=482,"exit_code":child.returncode,"tests":count}
        if not report["cases"]["regressions"]["passed"]:raise RuntimeError("Regression suite failed or delivery lacks the full 482-test baseline")
        for name,runner in RUNNERS:
            print("Starting "+name,flush=True)
            with (output/(name+".log")).open("w") as log:
                child=subprocess.run([sys.executable,str(root/runner),"--runtime",str(runtime),
                    "--output",str(output/name)],cwd=root,stdout=log,stderr=subprocess.STDOUT,timeout=1800)
            summary_path=output/name/"summary.json"
            result=json.loads(summary_path.read_text()) if summary_path.is_file() else {}
            passed=child.returncode==0 and result.get("passed") is True
            report["cases"][name]={"passed":passed,"exit_code":child.returncode,
                "summary":str(summary_path.relative_to(output)),
                "summary_sha256":hashlib.sha256(summary_path.read_bytes()).hexdigest() if summary_path.is_file() else None}
            if not passed:raise RuntimeError(name+" acceptance failed")
        for requirement,cases in REQUIREMENTS.items():
            report["requirements"][requirement]={"passed":all(report["cases"][case]["passed"] for case in cases),"evidence":cases}
        report["passed"]=len(report["requirements"])==9 and all(item["passed"] for item in report["requirements"].values())
    except Exception as error:
        report["error"]=str(error)
    finally:
        (output/"summary.json").write_text(json.dumps(report,indent=2)+"\n")
    return report

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime",required=True);parser.add_argument("--output",required=True)
    args=parser.parse_args()
    result=execute(args.runtime,args.output)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result["passed"] else 1)
