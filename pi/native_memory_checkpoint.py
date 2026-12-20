"""Volatile native checkpoint for isolated single-threaded Linux simulations.

The caller owns the frozen process. Branches inherit memory, including
native static variables and queued frames. File descriptors remain shared.
Never use for live cFS processes, connected sockets or external devices.
"""
import json,os,signal,sys,threading
from pathlib import Path


def branch(operation,timeout=90):
    if sys.platform!='linux' or threading.active_count()!=1 or len(list(Path('/proc/self/task').iterdir()))!=1:
        raise RuntimeError('Single-threaded Linux worker required')
    if type(timeout)!=int or not 0<timeout<=600:
        raise ValueError('Invalid branch timeout')
    rd,wr=os.pipe()
    try:
        pid=os.fork()
    except BaseException:
        os.close(rd)
        os.close(wr)
        raise
    if pid==0:
        try:
            os.close(rd)
            signal.signal(signal.SIGALRM,signal.SIG_DFL)
            signal.alarm(timeout)
            try:
                result=json.dumps([True,operation()],allow_nan=False)
            except BaseException as exc:
                result=json.dumps([False,repr(exc)])
            with os.fdopen(wr,'wb') as out:
                out.write(result.encode())
            os._exit(0)
        except BaseException:
            os._exit(1)
    os.close(wr)
    try:
        with os.fdopen(rd,'rb') as inp:
            data=inp.read()
    finally:
        _,status=os.waitpid(pid,0)
    if status:
        raise RuntimeError('Branch terminated with status '+str(status))
    ok,value=json.loads(data)
    if not ok:
        raise RuntimeError(value)
    return value
