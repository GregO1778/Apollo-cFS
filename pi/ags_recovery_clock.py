"""Map observed original AEA software time to physical mission time after reset.

FP8 TA1/TA2 are updated by TIMEA, not by the host CPU-cycle counter. Retained
restart can suspend TIMEA while original startup code runs. K must include that
observed loss as well as the unpowered interval. No original memory is patched.
"""
import math

def decode(words):
 if not isinstance(words,list) or len(words)!=2 or any(type(x) is not int or not 0<=x<=0o777777 for x in words):raise ValueError('Invalid original AEA clock words')
 high=words[0]-(1<<18) if words[0]&(1<<17) else words[0]
 return high*2+(words[1]&0o377777)/65536

def entry(ticks,*,allow_hours=False):
 if type(ticks) is not int or type(allow_hours) is not bool:raise ValueError('Integer clock ticks and explicit format required')
 if not allow_hours and not -2999<=ticks<=2999:raise ValueError('Observed K offset exceeds signed clock-entry envelope')
 if abs(ticks)*2>=1<<28:raise ValueError('Clock entry exceeds original DP range')
 hours,rest=divmod(abs(ticks)*2,360000);minutes,centiseconds=divmod(rest,6000)
 values=(hours,minutes,centiseconds);sign='-' if ticks<0 else '+'
 keys=[('-' if ticks<0 and v else '+')+f'{v:05d}' for v in values]
 registers=[sign+f'{v:05d}' for v in values]
 return dict(ticks=ticks,seconds=ticks/50,centiseconds=2*ticks,registers=registers,keys='V25E'+''.join(w+'E' for w in keys))

def correction(observations,outage,attachment_epoch,*,allow_hours=False):
 if not isinstance(observations,list) or len(observations)!=2:raise ValueError('Two original clock observations required')
 times=[];clocks=[]
 for row in observations:
  t=row['physical_seconds'];seq=row['sequence']
  if type(t) not in (int,float) or not math.isfinite(t) or type(seq) is not int or seq<0:raise ValueError('Invalid observed clock boundary')
  if abs(attachment_epoch+t-seq/50-outage)>1e-7:raise ValueError('Clock observation disconnected from physical scheduler')
  prior=row['prior']
  if prior['sequence']!=seq-1 or abs(t-prior['physical_seconds']-.02)>1e-7:raise ValueError('Clock transition missing preceding boundary')
  if abs(decode(row['words'])-decode(prior['words'])-2)>1e-7:raise ValueError('Original navigation clock did not advance two seconds')
  times.append(t);clocks.append(decode(row['words']))
 if abs(times[1]-times[0]-2)>.020001 or not 99<=observations[1]['sequence']-observations[0]['sequence']<=101:raise ValueError('Clock transitions not two seconds apart')
 if abs(clocks[1]-clocks[0]-2)>1e-7:raise ValueError('Original AEA software clock not progressing normally')
 measured=attachment_epoch+times[1]-clocks[1];ticks=round(measured*50)
 result=entry(ticks,allow_hours=allow_hours)
 if abs(measured-result['seconds'])>.010001:raise ValueError('Clock offset cannot be represented')
 return result
