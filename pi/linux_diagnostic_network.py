"""Run an entire cFS diagnostic (client and core) on private Linux loopback.

The namespace retains the invoking unprivileged host identity. Host network
interfaces, ports and IPC are untouched. Core-level IPC isolation is still
provided by DiagnosticIsolation. No fallback to shared host networking.
"""
import argparse,json,os,shutil,subprocess,sys
from pathlib import Path

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--evidence',type=Path,required=True);p.add_argument('--inside');p.add_argument('command',nargs=argparse.REMAINDER)
    a=p.parse_args();command=a.command[1:] if a.command[:1]==['--'] else a.command
    if sys.platform!='linux' or not command:raise RuntimeError('Linux diagnostic script required')
    namespace=os.readlink('/proc/self/ns/net')
    if a.inside:
        if namespace==a.inside:raise RuntimeError('Network namespace was not isolated')
        ip=shutil.which('ip')
        if not ip:raise RuntimeError('iproute2 is required; no diagnostic started')
        subprocess.run([ip,'link','set','lo','up'],check=True)
        a.evidence.parent.mkdir(parents=True,exist_ok=True)
        a.evidence.write_text(json.dumps(dict(host_network_namespace=a.inside,diagnostic_network_namespace=namespace,
            private_loopback=True,host_network_modified=False,uid_inside_namespace=os.getuid(),pid=os.getpid()),indent=2)+'\n')
        os.execv(sys.executable,[sys.executable,'-B',*command])
    launcher=shutil.which('unshare')
    if not launcher:raise RuntimeError('unshare is required; no diagnostic started')
    return subprocess.call([launcher,'--user','--map-current-user','--keep-caps','--net','--',sys.executable,'-B',str(Path(__file__).resolve()),
        '--inside',namespace,'--evidence',str(a.evidence.resolve()),'--',*command])

if __name__=='__main__':raise SystemExit(main())
