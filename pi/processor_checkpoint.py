"""Read trusted same-build four-engine bench checkpoints before starting cFS.

The expected archive SHA-256 must come from the original producer over a
trusted channel. Raw C data is ABI-specific. Never load user-supplied images.
"""
import hashlib,json,tarfile
from pathlib import Path
NAMES=('ORIG_CM','ORIG_LM','ORIG_AGS','ORIG_LVDC')


def pinned_files(path,pin,identity,barrier):
    with Path(path).open('rb') as f:
        if hashlib.file_digest(f,'sha256').hexdigest()!=pin:
            raise ValueError('Archive digest mismatch')
        f.seek(0)
        with tarfile.open(fileobj=f,mode='r:gz') as t:
            members=t.getmembers()
            index={x.name:x for x in members}
            if len(index)!=len(members):
                raise ValueError('Duplicate member')
            def read(name):
                m=index.get('out/'+name)
                if m is None or not m.isfile() or not 0<m.size<=4000000:
                    raise ValueError('Missing or invalid checkpoint component')
                return t.extractfile(m).read()
            meta=json.loads(read('report.json'))
            if meta.get('identity')!=identity or meta.get('start')!=0:
                raise ValueError('Runtime identity or origin mismatch')
            if meta.get('saved_barrier')!=barrier or type(barrier)!=int or barrier<=0:
                raise ValueError('Wrong restore boundary')
            result={}
            for name in NAMES:
                data=read(name)
                if hashlib.sha256(data).hexdigest()!=meta['hashes'].get(name):
                    raise ValueError('Processor checkpoint digest mismatch')
                result[name]=data
            return result



def instrument(source,save_at,end_at):
    """Only for a disposable copy of original_app.c in the isolated harness."""
    if type(save_at)!=int or type(end_at)!=int or not 0<save_at<end_at<2**31:
        raise ValueError('Invalid checkpoint interval')
    s=source
    s=s.replace('static void Publish(void){','#include "bench_checkpoint.h"\nstatic void Publish(void){')
    s=s.replace('if(status==CFE_SUCCESS && cpu_load(ImagePath)!=0)status=-1;','''if(status==CFE_SUCCESS && cpu_load(ImagePath)!=0)status=-1;
        if(status==CFE_SUCCESS && getenv("APOLLO_BENCH_RESTORE") && CheckpointFile("/tmp/in/" ORIGINAL_NAME,1))status=-1;''')
    s=s.replace('if(command->Operation==0)Paused=1;', '''if(command->Operation==0){
            Paused=1;
            if(!Fault && StepSequence==SAVE_INDEX && CheckpointFile("/tmp/out/" ORIGINAL_NAME,0))Fault=1;
            if(!Fault && StepSequence==END_INDEX && CheckpointFile("/tmp/out/end-" ORIGINAL_NAME,0))Fault=1;
        }''')
    if s.count('CheckpointFile(')!=3:raise ValueError('Unexpected cFS application source')

    return s.replace('SAVE_INDEX',str(save_at)).replace('END_INDEX',str(end_at))


def scheduled_instrument(source):
    """Same executable across distinct pause intervals in an isolated bench."""
    text=instrument(source,1,2)
    before='#include "bench_checkpoint.h"'
    if text.count(before)!=1:
        raise ValueError('Checkpoint header missing or duplicated')
    text=text.replace(before,before+"""
static unsigned long ApolloBenchBoundary(const char *name){
    const char *s=getenv(name);
    unsigned long n=0;
    if(!s || !*s || *s=='0')return 0;
    while(*s){
        if(*s<'0' || *s>'9' || n>(2147483647UL-(unsigned long)(*s-'0'))/10UL)return 0;
        n=n*10UL+(unsigned long)(*s++-'0');
    }
    return n;
}
""")
    marker='if(!Fault && StepSequence==1 && CheckpointFile'
    if text.count(marker)!=1:raise ValueError('Unexpected pause path')
    return text.replace(marker,'''unsigned long first=ApolloBenchBoundary("APOLLO_BENCH_CUT");
            unsigned long last=ApolloBenchBoundary("APOLLO_BENCH_END");
            if(!first || last<=first)Fault=1;
            if(!Fault && StepSequence==first && CheckpointFile''').replace(
            'StepSequence==2 && CheckpointFile','StepSequence==last && CheckpointFile')


def schedule(cut,end):
    if type(cut)!=int or type(end)!=int or not 0<cut<end<2**31:
        raise ValueError('Invalid bench schedule')
    return dict(APOLLO_BENCH_CUT=str(cut),APOLLO_BENCH_END=str(end))
