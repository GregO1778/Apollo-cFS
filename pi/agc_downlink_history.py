"""Version-specific Apollo 17 downlink reconstruction. GPL-2.0-or-later.

Definitions and arithmetic derive from the pinned VirtualAGC TSVs and
DecodeDigitalDownlink.c. Unknown physical units and missing TVC scaling remain
explicit; raw words are always retained. This is not a radio-link model.
"""
import hashlib,json,re
from pathlib import Path

ROOT=Path(__file__).resolve().parent/'references/agc-downlinks-v1'
FORMATS={'FMT_SP','FMT_DP','FMT_USP','FMT_OCT','FMT_2OCT','FMT_DEC','FMT_2DEC'}
CUSTOM={'FormatRrRange','FormatRrRangeRate','FormatLrVx','FormatLrVy','FormatLrVz','FormatLrRange','FormatEpoch','FormatEarthOrMoonSP','FormatEarthOrMoonDP','FormatHMEAS','FormatGtc','FormatAdotsOrOga','FormatDELV','FormatXACTOFF','FormatOTRUNNION','FormatHalfDP','FormatRDOT'}

def sp(word,scale=1):
    return (-(~word&0o37777) if word&0o40000 else word&0o37777)*scale/16384

def dp(high,low,scale=1):
    sign=-1 if high&0o40000 else 1
    if sign<0:high,low=~high,~low
    return sign*((high&0o37777)*16384+(low&0o37777))*scale/268435456

def value(field,words):
    i=field['index'];scale=field['scale'];fmt=field['format'];custom=field['custom'];w=words[i]
    pair=lambda s=scale:dp(w,words[i+1],s)
    if custom:
        if custom=='FormatEpoch':return dp(w,words[i+4],scale),None
        if custom=='FormatRrRange':return sp(w)*(75.04 if words[126]&4 else 9.38),None
        if custom=='FormatRrRangeRate':return (w-0o17000)*-.6278,None
        if custom in ('FormatLrVx','FormatLrVy','FormatLrVz'):return (w-12288.2)*{'FormatLrVx':-.6440,'FormatLrVy':1.212,'FormatLrVz':.8668}[custom],None
        if custom=='FormatLrRange':return sp(w)*(5.395 if words[126]&0o400 else 1.079),None
        if custom=='FormatEarthOrMoonSP':return sp(w,scale//(4 if words[76]&0o4000 else 1)),None
        if custom=='FormatEarthOrMoonDP':return pair(scale//(4 if words[84]&0o2000 else 1)),None
        if custom in ('FormatHMEAS','FormatGtc','FormatDELV','FormatHalfDP'):return pair()*{'FormatHMEAS':1.079,'FormatGtc':2.817,'FormatDELV':5.85,'FormatHalfDP':.5}[custom],None
        if custom=='FormatXACTOFF':return sp(w,scale)*85.41,None
        if custom=='FormatOTRUNNION':return (w-32768 if w&0o40000 else w)*45/16384+19.7754,None
        if custom=='FormatRDOT':return pair(1)*2*25766.1973,None
        if custom=='FormatAdotsOrOga':
            mode=words[84]&0o60000;dap=words[162]&0o70000
            if mode==0o20000:s=450.
            elif mode==0o40000:
                if i==20:s=16.
                elif dap==0o10000:s=12.5
                elif dap&0o30000!=0o20000:return None,'No supported RCS/TVC scale'
                elif not words[87]&0o400:return None,'Original decoder explicitly lacks this TVC scale'
                else:s=6.25
            else:return None,'No supported RCS/TVC scale'
            return pair(1)*s,None
        raise ValueError('Unsupported custom formatter')
    if fmt=='FMT_SP':return sp(w,scale),None
    if fmt=='FMT_DP':return pair(),None
    if fmt=='FMT_USP':return w*scale/32768,None
    if fmt=='FMT_OCT':return format(w,'05o'),None
    if fmt=='FMT_2OCT':return format(w,'05o')+format(words[i+1],'05o'),None
    if fmt=='FMT_DEC':return w,None
    if fmt=='FMT_2DEC':return 32768*w+words[i+1],None
    raise ValueError('Unsupported field format')

class Definitions:
    def __init__(self,program,root=ROOT):
        if program not in ('Artemis072','Luminary210'):raise ValueError('Exact Apollo 17 AGC program required')
        root=Path(root);manifest=json.loads((root/'manifest.json').read_text());self.identity=hashlib.sha256((root/'manifest.json').read_bytes()).hexdigest();self.program=program;self.lists={}
        for item in manifest['files']:
            path=root/item['path']
            if path.parent!=root or hashlib.sha256(path.read_bytes()).hexdigest()!=item['sha256']:raise ValueError('Pinned downlink source changed')
            match=re.fullmatch(r'ddd-([0-7]{5})-'+program+r'\.tsv',item['path'])
            if not match:continue
            rows=[];title=None
            for line_number,line in enumerate(path.read_text().splitlines(),1):
                if not line or line.startswith('#'):continue
                if '\t' not in line:
                    if title is not None:raise ValueError('Unexpected list title')
                    title=line;continue
                cols=line.split('\t')
                if len(cols)!=6 or not cols[0].isdigit():raise ValueError('Malformed source field')
                index=int(cols[0]);name,scale,fmt,custom,units=cols[1:]
                if not re.fullmatch(r'B?\d+',scale) or fmt not in FORMATS or custom and custom not in CUSTOM:raise ValueError('Unrecognized source field interpretation')
                if not 0<=index<200 or (fmt in ('FMT_DP','FMT_2DEC','FMT_2OCT') and index+1>=200) or custom=='FormatEpoch' and index+4>=200:raise ValueError('Field outside downlink list')
                rows.append(dict(index=index,name=name,scale=2**int(scale[1:]) if scale.startswith('B') else int(scale),scale_text=scale,format=fmt,custom=custom,units=units,source_file=path.name,source_line=line_number))
            self.lists[int(match[1],8)]=dict(title=title,fields=rows,sha256=item['sha256'])
        if len(self.lists)!=(5 if program=='Artemis072' else 6):raise ValueError('Incomplete Apollo 17 list definitions')

    def decode(self,words):
        if not isinstance(words,list) or len(words) not in (200,260) or any(type(w) is not int or not 0<=w<=0o77777 for w in words) or words[1] not in (0o77340,0o437):raise ValueError('Complete raw AGC downlink words and sync required')
        dump=words[0] in (0o1776,0o1777)
        if len(words)!=(260 if dump else 200):raise ValueError('Wrong downlink length')
        spec=self.lists.get(words[0]);fields=[]
        if spec and not dump:
            for field in spec['fields']:
                v,reason=value(field,words)
                fields.append(dict(field,value=v,decode_error=reason,physical_units_known=field['units']!='TBD',units=None if field['units']=='TBD' else field['units']))
        return dict(program=self.program,id_octal=format(words[0],'05o'),kind='erasable_dump' if dump else 'known_list' if spec else 'unknown_list',title=spec['title'] if spec else None,raw_words=list(words),fields=fields,definitions_sha256=self.identity,unresolved_values=sum(f['decode_error'] is not None for f in fields),unspecified_units=sum(not f['physical_units_known'] for f in fields))

class Framer:
    """Independent per-computer framing; consume every raw output in order."""
    def __init__(self,definitions):
        self.definitions=definitions;self.words=[];self.word_order=0;self.expected=200;self.zero=100;self.sequence=0;self.cycle=0;self.start_cycle=None;self.completed=0;self.aborted=0;self.orphan_words=0;self.discarded_words=0
    def _abort(self):
        if self.words:self.aborted+=1;self.discarded_words+=len(self.words)
        self.words=[];self.start_cycle=None
    def consume(self,frame):
        if not isinstance(frame,dict) or set(frame)!={'address','value','cycle','sequence'} or any(type(v) is not int or v<0 for v in frame.values()) or frame['sequence']!=self.sequence+1 or frame['cycle']<self.cycle:raise ValueError('Missing, duplicate or reversed AGC wire output')
        channel=frame['address'];word=frame['value']
        if channel>=1024 or word>=1<<32:raise ValueError('Raw frame exceeds adapter width')
        if channel in (0o13,0o34,0o35) and word>0o77777:raise ValueError('AGC downlink word exceeds 15 bits')
        self.sequence=frame['sequence'];self.cycle=frame['cycle']
        if channel==0o13:self.word_order=word&0o100;return None
        if channel not in (0o34,0o35):return None
        n=len(self.words)
        if channel==0o34:
            if n%2 or n==0 and self.word_order:self._abort();self.orphan_words+=1;return None
            if n and not self.word_order and n!=self.zero:self._abort();n=0
            if n==0:
                self.expected=260 if word in (0o1776,0o1777) else 200;self.zero=-1 if self.expected==260 else 100;self.start_cycle=self.cycle
        else:
            if not n%2 or n==1 and (word not in (0o77340,0o437) or self.word_order) or n>1 and not self.word_order and n!=self.zero+1:self._abort();self.orphan_words+=1;return None
        self.words.append(word)
        if len(self.words)==self.expected:
            result=self.definitions.decode(self.words);result.update(start_cycle=self.start_cycle,end_cycle=self.cycle,end_sequence=self.sequence);self.completed+=1;self.words=[];self.start_cycle=None;return result
        return None
    def status(self):return dict(completed_lists=self.completed,aborted_lists=self.aborted,orphan_words=self.orphan_words,discarded_words=self.discarded_words,pending_words=len(self.words),last_sequence=self.sequence,last_cycle=self.cycle)
