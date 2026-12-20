"""Immutable, digest-pinned cFS deterministic replay checkpoints."""
from pathlib import Path
import os,json,tempfile,hashlib
from fleet_checkpoint import validate,MAX_BYTES


def decode(raw,identity,sha256):
    if len(raw)>MAX_BYTES or hashlib.sha256(raw).hexdigest()!=sha256:
        raise ValueError('Checkpoint file size or digest mismatch')
    bundle=json.loads(raw)
    validate(bundle,identity)
    return bundle


def load(path,identity,sha256):
    with Path(path).open('rb') as f:
        return decode(f.read(MAX_BYTES+1),identity,sha256)


def persist(path,bundle,identity):
    path=Path(path)
    raw=json.dumps(bundle,sort_keys=True,allow_nan=False).encode()
    pin=hashlib.sha256(raw).hexdigest()
    decode(raw,identity,pin)
    with tempfile.NamedTemporaryFile(dir=path.parent,delete=False) as f:
        temp=Path(f.name)
        try:
            f.write(raw)
            f.flush()
            os.fsync(f.fileno())
        except BaseException:
            f.close()
            temp.unlink(missing_ok=True)
            raise
    try:
        if os.name=="nt":
            os.rename(temp,path)
        else:
            os.link(temp,path)
    finally:
        temp.unlink(missing_ok=True)
    if os.name=='posix':
        fd=os.open(path.parent,os.O_RDONLY)
        try:os.fsync(fd)
        finally:os.close(fd)
    load(path,identity,pin)
    return pin

