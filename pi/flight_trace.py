"""Bounded flight trace evidence: ordered canonical SHA-256 plus recent records."""
import collections,copy,hashlib,json

class TraceRecords:
    def __init__(self,tail=16):
        if type(tail) is not int or tail<12:raise ValueError('Trace tail must retain at least 12 records')
        self.tail=collections.deque(maxlen=tail);self.digest=hashlib.sha256();self.count=0
    def append(self,value):
        data=json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')+b'\n'
        self.digest.update(data);self.count+=1;self.tail.append(copy.deepcopy(value))
    def extend(self,values):
        for value in values:self.append(value)
    def __getitem__(self,key):
        if not isinstance(key,slice) or key.start is None or key.start>=0 or key.stop is not None or key.step is not None:raise ValueError('Only recent-tail slicing supported')
        if -key.start>self.tail.maxlen:raise ValueError('Requested records exceed retained tail')
        return list(self.tail)[key]
    def snapshot(self):return dict(record_count=self.count,ordered_sha256=self.digest.hexdigest(),encoding='UTF-8 canonical sorted compact JSON lines',recent=list(self.tail))
