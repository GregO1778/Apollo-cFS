"""Require a fresh run to reproduce an interrupted recording before accepting a tail.

Every new row remains part of the NEW session. Nothing is appended to the
interrupted history. Only the UUID is normalized for prefix comparison.
"""
import hashlib
import json
from pathlib import Path
from boundary_recording import checksum

class PrefixGuard:
    def __init__(self, manifest, original_session):
        if manifest.get('complete') is not False or manifest.get('output_counts_reconciled') is not False:
            raise ValueError('Use a verified incomplete prefix')
        self.limit=manifest['ledger']['barriers']
        self.target=manifest['final_chain']
        if type(self.limit)!=int or self.limit<1 or len(self.target)!=64 or not original_session:
            raise ValueError('Invalid prefix metadata')
        self.old=original_session
        self.current=None
        self.previous='0'*64
        self.position=0
        self.matched=False
        self.failed=False

    @classmethod
    def load(cls, manifest_path, directory):
        m=json.loads(Path(manifest_path).read_bytes())
        files=sorted(Path(directory).glob('*.part*.jsonl'))
        if [f.name for f in files]!=sorted(m['sha256']) or not files:
            raise ValueError('Missing or extra recording parts')
        for p in files:
            with p.open('rb') as stream:
                if hashlib.file_digest(stream,'sha256').hexdigest()!=m['sha256'][p.name]:
                    raise ValueError('Changed recording part')
        with files[0].open('rb') as stream:
            first=json.loads(stream.readline())
        return cls(m,first['state']['session_id'])

    def observe(self,row):
        if self.failed:raise ValueError('Rejected prefix')
        if self.matched:return
        self.failed=True
        state=dict(row['state'])
        if self.position==0:
            self.current=state['session_id']
        if (not self.current or self.current==self.old or state['session_id']!=self.current
            or row['kind']!=('start' if self.position==0 else 'barrier')
            or row['index']!=self.position or state['sequence']!=self.position):
            raise ValueError('Invalid replacement history')
        state['session_id']=self.old
        self.previous=checksum(dict(row,state=state,previous_sha256=self.previous))
        if self.position==self.limit:
            if self.previous!=self.target:raise ValueError('Replacement diverged from original prefix')
            self.matched=True
        self.position+=1
        self.failed=False
