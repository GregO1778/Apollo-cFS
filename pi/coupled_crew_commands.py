"""Route generic crew-loader execution through an owned physical flight link."""
import math
class CoupledCrewCommands:
 def __init__(self,raw_command,status,key,advance):
  self.raw_command=raw_command;self.status=status;self.key=key;self.advance=advance
 def __call__(self,request):
  command=request.get('command')
  if command=='key':self.key(request['key']);return self.status()
  if command=='step':
   seconds=request.get('seconds')
   if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0 or abs(round(seconds/.02)*.02-seconds)>1e-8:raise ValueError('Crew wait requires nonnegative 20 ms flight boundaries')
   self.advance(seconds);return self.status()
  return self.raw_command(request)
