"""Explicit erased-core boot diagnostic; navigation/control remain unqualified.

AGS program restoration is a simulator image reload, not historical onboard
loading hardware. AGC immutable rope is checked unchanged by the adapter.
"""
import copy
from original_runtime import Computer
from original_cfs_client import TARGETS
PROGRAMS={'LM':'Luminary210','CM':'Artemis072','AGS':'FP8'}
def observe(name,c=None,bridge=None):
 s=copy.deepcopy(bridge.states[name]['state']) if bridge else c.status();bits=18 if name=='AGS' else 16;n=4096 if name=='AGS' else 2048
 words=[]
 for i in range(n):
  v=bridge.command(name,'memory_read',i)['input_read'] if bridge else c.lib.cpu_memory(0 if name=='AGS' else i//256,i if name=='AGS' else i%256)
  words.append(v&((1<<bits)-1))
 fields=('cycles','core_lost','pc','a','q','output_writes')
 result={k:s[k] for k in fields}
 for k in ('pc','a','q'):result[k]&=(1<<bits)-1
 result['memory']=words
 if name=='AGS':result['ports']=s['ports']
 return result

def assess(f):
 errors=[]
 def need(ok,why):
  if not ok:errors.append(why)
 try:
  name=f['computer'];need(name in PROGRAMS,'Unknown computer');a=f['before'];z=f['erased'];b=f['boot'];e=f['after'];initial=f['initial'];n=4096 if name=='AGS' else 2048
  need(all(len(x['memory'])==n for x in (initial,a,z,b,e)),'Incomplete core observations')
  need(any(a['memory']) and z['memory']==[0]*n and z['core_lost']==1,'Core was not actually erased')
  need(a['cycles']==z['cycles']==b['cycles'] and not b['core_lost'],'Restart rewound clock or retained loss')
  need(b['memory']==initial['memory'] and b['memory']!=a['memory'],'Boot did not reconstruct initial image state')
  need(b['pc']==initial['pc'] and e['cycles']>b['cycles'] and e['output_writes']>b['output_writes'] and not e['core_lost'],'Original software did not execute after boot')
  if name=='AGS':need(b['ports'][16]==0o777777 and not any(b['ports'][:16]),'Unsafe AGS startup outputs')
 except (KeyError,TypeError,ValueError,IndexError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,navigation_requalified=False,historical_hardware_loader=False)

def execute(name,bridge=None):
 if name not in PROGRAMS:raise ValueError('Unknown computer')
 c=None if bridge else Computer(PROGRAMS[name]);sequence=0
 def snap():return observe(name,c,bridge)
 def action(op):
  if bridge:bridge.command(name,op)
  else:c.command(dict(command=op))
 def advance():
  nonlocal sequence
  for _ in range(100):
   sequence+=1
   if bridge:
    for target in TARGETS:bridge.command(target,'step',sequence,2)
   else:c.advance(.02,ceil_boundary=True)
 initial=snap();advance();before=snap();action('core_erase');erased=snap();action('core_restart');boot=snap();advance();after=snap()
 f=dict(computer=name,initial=initial,before=before,erased=erased,boot=boot,after=after);f['audit']=assess(f);f['passed']=f['audit']['passed'];return f
