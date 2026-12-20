"""Linux collision fixture: all allocations happen inside disposable namespaces."""
import argparse,ctypes,json,os,subprocess,sys
from pathlib import Path
from isolated_cfs import DiagnosticIsolation

KEY=0x41504743
ROOT=Path(__file__).resolve()

def ipc():return os.readlink('/proc/self/ns/ipc')

def allocate(size,marker):
    libc=ctypes.CDLL(None,use_errno=True)
    libc.shmget.argtypes=[ctypes.c_int,ctypes.c_size_t,ctypes.c_int];libc.shmget.restype=ctypes.c_int
    libc.shmat.argtypes=[ctypes.c_int,ctypes.c_void_p,ctypes.c_int];libc.shmat.restype=ctypes.c_void_p
    # Linux IPC_CREAT | IPC_EXCL: never attach to or overwrite an existing key.
    shmid=libc.shmget(KEY,size,0o1000|0o2000|0o600)
    if shmid<0:raise OSError(ctypes.get_errno(),'Exclusive fixture allocation failed')
    address=libc.shmat(shmid,None,0)
    if address==ctypes.c_void_p(-1).value:raise OSError(ctypes.get_errno(),'Fixture attachment failed')
    ctypes.memmove(address,marker,len(marker))
    return shmid,address

def launch(role):
    isolation=DiagnosticIsolation()
    result=subprocess.run(isolation.command([sys.executable,str(ROOT),'--worker',role,'--parent-ipc',ipc()]),
        capture_output=True,text=True,timeout=30,check=True)
    return json.loads(result.stdout)

def worker(role,parent):
    if not parent or ipc()==parent:raise RuntimeError('Fixture refuses allocation outside a new IPC namespace')
    marker=b'parent sentinel' if role=='sentinel' else b'isolated child'
    shmid,address=allocate(4096 if role=='sentinel' else 8192,marker)
    result=dict(namespace=ipc(),pid=os.getpid(),shmid=shmid)
    if role=='sentinel':
        before=Path('/proc/sysvipc/shm').read_text()
        result['children']=[launch('child') for _ in range(3)]
        assert all(c['namespace']!=ipc() for c in result['children'])
        assert ctypes.string_at(address,len(marker))==marker
        assert Path('/proc/sysvipc/shm').read_text()==before
        result['same_key_different_sizes_passed']=True
        result['sentinel_unchanged']=True
    # Intentionally no IPC_RMID: kernel namespace teardown must reclaim memory.
    return result

def run():
    before=Path('/proc/sysvipc/shm').read_text()
    result=launch('sentinel')
    pids={result['pid'],*(c['pid'] for c in result['children'])}
    rows=Path('/proc/sysvipc/shm').read_text().splitlines()
    header=rows[0].split();creator=header.index('cpid')
    assert not any(int(row.split()[creator]) in pids for row in rows[1:])
    return dict(passed=True,fixture=result,host_namespace=ipc(),owned_segments_in_host=False,
        host_segments_removed=False,host_table_before=before,host_table_after='\n'.join(rows)+'\n')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--worker',choices=('sentinel','child'));p.add_argument('--parent-ipc');p.add_argument('--output',type=Path)
    a=p.parse_args()
    if a.worker:print(json.dumps(worker(a.worker,a.parent_ipc)))
    else:
        if not a.output:p.error('--output is required')
        a.output.write_text(json.dumps(run(),indent=2)+'\n',encoding='utf-8')
        print('PASS: private namespace collision and lifetime checks')
