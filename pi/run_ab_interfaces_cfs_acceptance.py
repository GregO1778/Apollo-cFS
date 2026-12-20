"""Software interface acceptance; physical/historical qualification stays in C/D/F."""
import argparse
import json
import time
from pathlib import Path
from isolated_cfs import DiagnosticIsolation
from cfs_console_service import stop_children

def isolated(runtime, output, name, execute):
    core=None
    result={"passed":False}
    try:
        with (output/(name+"-core.log")).open("w") as log:
            isolation=DiagnosticIsolation()
            core=isolation.start(Path(runtime),log)
            deadline=time.monotonic()+30
            while "OPERATIONAL" not in (output/(name+"-core.log")).read_text(errors="replace"):
                if core.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError("cFS startup failed")
                time.sleep(.1)
            result=execute()
            result["isolation"]=isolation.evidence(core)
    except Exception as error:
        result.update(passed=False,error=str(error))
    finally:
        if core is not None:
            stop_children([core])
            result["core_stopped"]=core.poll() is not None
            result["passed"] = result.get("passed") is True and result["core_stopped"]
        (output/(name+".json")).write_text(json.dumps(result,indent=2)+"\n")
    compact={key:result[key] for key in ("passed","error","core_stopped","native_comparison","native_matrix_matches","alignment_assessment","attitude_cdu") if key in result}
    compact["evidence"]=name+".json"
    if "frames" in result:compact["output_counts"]={key:len(value) for key,value in result["frames"].items()}
    if "checks" in result:compact["assertions"]=len(result["checks"])
    if "procedure" in result:compact["procedure"]=result["procedure"]
    return compact

def execute(runtime, output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    report=dict(passed=False,cases={},scope="Verified software behavior",
                physical_calibration_validated=False,historical_flight_validated=False)
    try:
        from electrical_acceptance import run as electrical
        native=electrical(native=True)
        (output/"electrical-native.json").write_text(json.dumps(native,indent=2)+"\n")
        if not native["passed"]:raise ValueError("Native electrical acceptance failed")
        def electrical_case():
            actual=electrical()
            actual["native_comparison"]={key:actual.get(key)==native[key] for key in ("frames","contacts")}
            actual["passed"] &= all(actual["native_comparison"].values())
            return actual
        report["cases"]["electrical"]=isolated(runtime,output,"electrical",electrical_case)
        if not report["cases"]["electrical"]["passed"]:raise ValueError("Electrical comparison failed")

        from cm_star_alignment import procedure
        from lm_star_alignment import assess
        from navigation_initialization import run_native
        from cfs_procedure import run
        scenario=procedure()
        (output/"cm-p51-procedure.json").write_text(json.dumps(scenario,indent=2)+"\n")
        expected=run_native({"procedure":scenario})
        expected["alignment_assessment"]=assess(expected,"CM") if expected["passed"] else {"passed":False}
        (output/"cm-p51-native.json").write_text(json.dumps(expected,indent=2)+"\n")
        if not expected["alignment_assessment"]["passed"]:raise ValueError("Native CM P51 failed")
        def alignment_case():
            actual=run(scenario)
            actual["alignment_assessment"]=assess(actual,"CM") if actual["passed"] else {"passed":False}
            actual["native_matrix_matches"]=(
                actual.get("final_computers",{}).get("CM",{}).get("state",{}).get("pgns_initialization",{}).get("reference_matrix")
                ==expected["final_computers"]["CM"]["state"]["pgns_initialization"]["reference_matrix"])
            actual["passed"] &= actual["alignment_assessment"]["passed"] and actual["native_matrix_matches"]
            return actual
        report["cases"]["cm_p51"]=isolated(runtime,output,"cm-p51",alignment_case)
        if not report["cases"]["cm_p51"]["passed"]:raise ValueError("CM P51 comparison failed")

        from cfs_vehicle import run as vehicle
        root=Path(__file__).resolve().parent
        config=json.loads((root/"scenarios/cfs-attitude-cdu-configuration.json").read_text())
        scenario=json.loads((root/"scenarios/cfs-cdu-recovery.json").read_text())
        def recovery_case():
            result=vehicle(6,configuration=config,navigation=True,procedure=scenario,attitude_cdu=True)
            result["passed"]=(result.get("completed") is True and result.get("all_computers_paused") is True
                and result.get("procedure",{}).get("passed") is True
                and result.get("attitude_cdu",{}).get("functional_recoveries",0)>=1
                and result.get("attitude_cdu",{}).get("reacquiring") is False)
            return result
        report["cases"]["cdu_recovery"]=isolated(runtime,output,"cdu-recovery",recovery_case)
        report["passed"]=all(item["passed"] for item in report["cases"].values())
    except Exception as error:
        report["error"]=str(error)
    finally:
        (output/"summary.json").write_text(json.dumps(report,indent=2)+"\n")
    return report

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime",required=True)
    parser.add_argument("--output",required=True)
    args=parser.parse_args()
    import signal
    def terminate(signum,frame):raise RuntimeError("Acceptance interrupted")
    signal.signal(signal.SIGTERM,terminate)
    result=execute(args.runtime,args.output)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result["passed"] else 1)
