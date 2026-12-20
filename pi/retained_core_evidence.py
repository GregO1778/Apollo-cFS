"""Independent retained-core reset contract for the declared engineering model.

GOJAM changes AGC Q/Z only. AEA startup retains all 4096 words. This checks
emulator state, not physical core-memory retention or analog brownout behavior.
"""
def assess(record):
 errors=[]
 try:
  name=record['computer'];a=record['before'];b=record['after'];size={'LM':2048,'AGS':4096}[name]
  if len(a['memory'])!=size or len(b['memory'])!=size:raise ValueError('Incomplete retained-core observation')
  maximum=65535 if name=='LM' else 262143
  if any(type(x) is not int or not 0<=x<=maximum for x in a['memory']+b['memory']):raise ValueError('Invalid retained word')
  if a['cycles']!=b['cycles']:errors.append('Reset advanced or rewound original clock')
  expected=list(a['memory'])
  if name=='LM':
   expected[2]=a['memory'][5];expected[5]=0o4000
   if b['pc']!=0o4000:errors.append('GOJAM entry differs')
  else:
   entry=0o6000 if ((a['memory'][0o6000]>>12)&0o76) in (0o40,0o72,0o70) else 1
   if b['pc']!=entry or any(b[k]!=0 for k in ('a','q','index','overflow','halt')):errors.append('AEA startup registers differ')
   if b['ports'][16]!=0o777777 or any(v for i,v in enumerate(b['ports']) if i!=16):errors.append('AEA outputs not reset safely')
  if b['memory']!=expected:errors.append('Retained core differs from reset contract')
 except (KeyError,TypeError,ValueError,IndexError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,hardware_calibrated=False)

def capture(session,name):
 import copy
 state=copy.deepcopy(session.bridge.states[name]['state']) if session.bridge else session.computers[name].status()
 size=2048 if name=='LM' else 4096
 def read(i):
  value=session.bridge.command(name,'memory_read',i)['input_read'] if session.bridge else session.computers[name].lib.cpu_memory(i//256 if name=='LM' else 0,i%256 if name=='LM' else i)
  bits=16 if name=='LM' else 18
  valid=type(value) is int and (-(1<<(bits-1))<=value<(1<<bits) or (1<<32)-(1<<(bits-1))<=value<1<<32)
  if not valid:
   raise ValueError('Invalid original memory observation')
  return value&((1<<bits)-1)
 state={k:state[k] for k in (('cycles','pc') if name=='LM' else ('cycles','pc','a','q','index','overflow','halt','ports'))}
 state['memory']=[read(i) for i in range(size)]
 return state
