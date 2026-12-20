"""Linux supervised-console execution acceptance; requires free bridge ports."""
import argparse,json,subprocess,sys,time
from pathlib import Path
from cfs_browser_acceptance import run


def accept(runtime, output, port=8095):
    output=Path(output).resolve()
    output.mkdir(parents=True,exist_ok=False)
    report=dict(passed=False,full_mission_validated=False,real_time_validated=False)
    process=None
    try:
        with (output/'supervisor.log').open('w') as log:
            process=subprocess.Popen([sys.executable,str(Path(__file__).with_name('cfs_console_service.py')),
                '--runtime',str(Path(runtime).resolve()),'--output',str(output/'service'),'--port',str(port)],
                stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
            deadline=time.monotonic()+60
            while True:
                if process.poll() is not None:raise RuntimeError('Supervisor exited before ready; see supervisor.log')
                try:
                    status=json.loads((output/'service/status.json').read_text(encoding='utf-8'))
                    if status['status']=='ready':break
                except FileNotFoundError:pass
                if time.monotonic()>deadline:raise TimeoutError('Supervisor readiness deadline exceeded')
                time.sleep(.1)
            report['startup']=status
            report['execution']=run(f'http://127.0.0.1:{port}', already_connected=True)
            if not report['execution']['passed']:raise RuntimeError('Browser execution acceptance failed')
    except Exception as error:
        report['error']=str(error)
    finally:
        if process is not None:
            try:
                if process.poll() is None:
                    process.terminate()
                process.wait(timeout=45)
                report['supervisor_exit_code']=process.returncode
                status=json.loads((output/'service/status.json').read_text(encoding='utf-8'))
                report['shutdown']=status
                children=[status.get('core_pid'),status.get('browser_pid')]
                report['children_exited']=all(type(pid) is int and not Path(f'/proc/{pid}').exists() for pid in children)
                report['passed']=bool(not report.get('error') and report.get('execution',{}).get('passed')
                    and process.returncode==0 and status['status']=='stopped' and report['children_exited'])
            except Exception as error:
                report['cleanup_error']=str(error)
                report['passed']=False
        (output/'result.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--port',type=int,default=8095)
    args=parser.parse_args()
    result=accept(args.runtime,args.output,args.port)
    print('PASS' if result['passed'] else 'FAIL: '+result.get('error',result.get('cleanup_error','shutdown verification failed')))
    raise SystemExit(0 if result['passed'] else 1)
