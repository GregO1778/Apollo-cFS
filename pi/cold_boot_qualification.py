"""Fresh image observation contract before isolated cold navigation startup."""
from pathlib import Path
import hashlib,json
import original_runtime

def image_words(name):
 if name=='LM':words=[0]*2048;words[5]=0o4000;return words
 if name!='AGS':raise ValueError('LM/AGS boot required')
 data=(original_runtime.ROOT/'programs/FP8/FP8.bin').read_bytes()
 if len(data)!=4096*4:raise ValueError('Complete pinned FP8 image required')
 return [int.from_bytes(data[i:i+4],'little')&0o777777 for i in range(0,len(data),4)]

def assess(cores):
 errors=[]
 try:
  if set(cores)!= {'LM','AGS'}:raise ValueError('Both original core records required')
  for name,c in cores.items():
   a,z,b=c['before'],c['erased'],c['boot'];expected=image_words(name);n=len(expected)
   for row in (a,z,b):
    if type(row['cycles']) is not int or row['cycles']<0 or type(row['core_lost']) is not int or any(type(v) is not int or not 0<=v<=(0o777777 if name=='AGS' else 65535) for v in row['memory']):raise ValueError('Invalid original core observation')
   if len(a['memory'])!=n or not any(a['memory']) or z['memory']!=[0]*n or z['core_lost']!=1:errors.append(name+': missing complete erasure')
   if b['memory']!=expected or b['core_lost']!=0 or not a['cycles']==z['cycles']==b['cycles']:errors.append(name+': boot identity or clock differs')
   if b['pc']!=(0o4000 if name=='LM' else 0o6000):errors.append(name+': unexpected boot entry')
   if name=='AGS' and (b['ports'][16]!=0o777777 or any(b['ports'][:16])):errors.append('Unsafe AGS startup outputs')
 except (KeyError,TypeError,ValueError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,navigation_qualified=False,digest=hashlib.sha256(json.dumps(cores,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest() if not errors else None)
