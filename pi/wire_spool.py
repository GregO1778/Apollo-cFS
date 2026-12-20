"""Bounded transport for mission_wire_relay. No CPU or vehicle checkpoint.

Place the sender directory on temporary memory. Drain complete chunks to a
durable receiver before acknowledging. One producer, one consumer per run.
Final success still requires mission_wire_relay.receive and end counts.
"""
import hashlib
import io
import os
import re
import time
import uuid
from pathlib import Path

CHUNK=re.compile(r"([0-9]{8})-([0-9a-f]{64})[.]chunk")
def digest(data):
    return hashlib.sha256(data).hexdigest()

def publish(path,data):
    temp=path.with_suffix('.'+uuid.uuid4().hex+'.writing')
    with temp.open('xb') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    if path.exists():raise FileExistsError(path)
    os.replace(temp,path)
    if os.name=='posix':
        fd=os.open(path.parent,os.O_RDONLY)
        try:os.fsync(fd)
        finally:os.close(fd)

class Spool:
    def __init__(self,directory,capacity=32,chunk_bytes=4*1024*1024,wait=None):
        if type(capacity)!=int or capacity<1 or type(chunk_bytes)!=int or chunk_bytes<1:
            raise ValueError('Invalid buffer budget')
        self.root=Path(directory)
        self.root.mkdir(mode=0o700,exist_ok=False)
        self.capacity=capacity
        self.size=chunk_bytes
        self.seq=0
        self.buffer=bytearray()
        self.wait=wait if wait is not None else lambda:time.sleep(.5)
        self.closed=False

    def write(self,data):
        if self.closed or not data or len(data)>self.size or not data.endswith(b'\n'):
            raise ValueError('Invalid or oversized wire row')
        if len(data)+len(self.buffer)>self.size:self.seal()
        self.buffer.extend(data)
        return len(data)

    def flush(self):
        # Sender flushes after each row. Publish only sealed chunks.
        pass

    def seal(self):
        if not self.buffer:return
        while sum(1 for _ in self.root.glob('*.chunk'))>=self.capacity:self.wait()
        publish(self.root/f'{self.seq:08d}-{digest(self.buffer)}.chunk',self.buffer)
        self.seq+=1
        self.buffer.clear()

    def finish(self):
        if self.closed:raise ValueError('Already closed')
        self.seal()
        publish(self.root/'count',str(self.seq).encode())
        self.closed=True

def acknowledge(directory,receipt):
    if CHUNK.fullmatch(receipt) is None:raise ValueError('Invalid receipt')
    path=Path(directory)/receipt
    if not path.exists():return False
    if path.is_symlink() or digest(path.read_bytes())!=receipt[9:-6]:
        raise ValueError('Stale receipt')
    path.unlink()
    return True

class Inbox:
    def __init__(self,directory):
        self.root=Path(directory)
        self.root.mkdir(parents=True,exist_ok=True)
        self.seq=0
        for file in sorted(self.root.glob('*.chunk')):
            self.check(file.name,file.read_bytes(),self.seq)
            self.seq+=1

    @staticmethod
    def check(name,data,n):
        m=CHUNK.fullmatch(name)
        if not m or int(m[1])!=n or digest(data)!=m[2] or not data.endswith(b'\n'):
            raise ValueError('Truncated, reordered or corrupted chunk')

    def store(self,name,data):
        m=CHUNK.fullmatch(name)
        if not m:raise ValueError('Invalid name')
        n=int(m[1])
        self.check(name,data,n)
        path=self.root/name
        if n<self.seq:
            if not path.exists() or path.read_bytes()!=data:raise ValueError('Conflicting retry')
        elif n==self.seq:
            publish(path,data)
            if digest(path.read_bytes())!=m[2]:raise OSError('Disk verification failed')
            self.seq+=1
        else:raise ValueError('Missing predecessor')
        return name

    def reader(self,count):
        if type(count)!=int or count<=0 or count!=self.seq:raise ValueError('Incomplete spool')
        files=sorted(self.root.glob('*.chunk'))
        if len(files)!=count:raise ValueError('Changed spool')
        def chunks():
            for n,p in enumerate(files):
                data=p.read_bytes()
                self.check(p.name,data,n)
                yield io.BytesIO(data)
        return ChunkReader(chunks())

class ChunkReader:
    def __init__(self,chunks):
        self.chunks=chunks
        self.current=io.BytesIO()
    def readline(self,limit=-1):
        while True:
            line=self.current.readline(limit)
            if line:return line
            self.current=next(self.chunks,None)
            if self.current is None:
                self.current=io.BytesIO()
                return b''
    def read(self,n):
        if n!=1:raise ValueError('Only EOF probe supported')
        return self.readline(1)
