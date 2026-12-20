"""Private IPC for disposable Linux cFS diagnostics, not persistent consoles.

unshare execs the core without a supervisor/fork, so Popen retains ownership of
the actual core PID. Network and filesystem namespaces are left unchanged.
No fallback to host IPC and no removal of host shared-memory segments.
"""
import json,os,re,shutil,subprocess,sys
from pathlib import Path

class DiagnosticIsolation:
    def __init__(self):
        if sys.platform!='linux':raise RuntimeError('Isolated cFS diagnostics require Linux')
        self.launcher=shutil.which('unshare')
        if not self.launcher:raise RuntimeError('Isolated cFS diagnostics require util-linux unshare')
        self.host_ipc=os.readlink('/proc/self/ns/ipc')
        self.host_user=os.readlink('/proc/self/ns/user')
        code="import os,json;print(json.dumps(dict(ipc=os.readlink('/proc/self/ns/ipc'),user=os.readlink('/proc/self/ns/user'),uid=os.getuid(),gid=os.getgid())))"
        try:
            result=subprocess.run(self.command([sys.executable,'-c',code]),capture_output=True,text=True,timeout=10)
        except (OSError,subprocess.TimeoutExpired) as error:
            raise RuntimeError('Cannot verify private IPC support; no diagnostic started') from error
        if result.returncode:
            raise RuntimeError('Private IPC unavailable; no diagnostic started: '+result.stderr.strip()[:500])
        try:state=json.loads(result.stdout)
        except (ValueError,TypeError) as error:raise RuntimeError('Invalid IPC isolation probe response') from error
        valid=isinstance(state,dict) and all(isinstance(state.get(n),str) and re.fullmatch(n+r':\[\d+\]',state[n]) for n in ('ipc','user'))
        if not valid or state['ipc']==self.host_ipc or state['user']==self.host_user or type(state.get('uid')) is not int or type(state.get('gid')) is not int or state['uid']!=os.getuid() or state['gid']!=os.getgid():
            raise RuntimeError('IPC probe did not establish isolated namespaces with the current identity')

    def command(self,arguments):
        return [self.launcher,'--user','--map-current-user','--ipc','--',*arguments]

    def start(self,runtime,log):
        return subprocess.Popen(self.command(['./core-cpu1']),cwd=Path(runtime),
            stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)

    def evidence(self,process):
        if process.poll() is not None:raise RuntimeError('Diagnostic core exited before isolation verification')
        try:
            ipc=os.readlink(f'/proc/{process.pid}/ns/ipc')
            user=os.readlink(f'/proc/{process.pid}/ns/user')
        except OSError as error:raise RuntimeError('Cannot verify running diagnostic namespace') from error
        if ipc==self.host_ipc or user==self.host_user:
            raise RuntimeError('Diagnostic core is not in private IPC and user namespaces')
        return dict(mode='private Linux IPC namespace',pid=process.pid,ipc_namespace=ipc,
            user_namespace=user,host_ipc_namespace=self.host_ipc,host_user_namespace=self.host_user,
            network_namespace_changed=False,host_segments_removed=False,
            reset_memory_persists_after_exit=False)
