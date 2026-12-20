"""Decoded IU command/reset handshake through real LVDC PIO instructions.
Diagnostic words occupy previously empty memory. Archived mission words stay
unchanged; this does not claim execution of the flight DCS command interpreter.
"""
import hashlib
from pathlib import Path
from original.lvdc_image import read_tsv,write_tsv
from original_runtime import Computer
from saturn_sequence_acceptance import FOLDER
from iu_command_receiver import IuCommandReceiver

def configuration():return dict(powered=True,initial_enabled=False,failed_enable=False,shorted_enable=False,stuck_reset=False,transfer_s=.175,provenance='Decoded LVDA boundary; 175ms command interval from NASA TM X-53350, optional enable contact topology estimated')
def write_harness(path):
 path=Path(path)
 if path.exists():raise ValueError('New diagnostic image required')
 original=read_tsv(FOLDER/'LVDC-AS512.tsv');words=dict(original)
 instructions=[(0o43<<5)|0o12,(0o24<<5)|0o12,(0o57<<5)|0o12,(0o20<<5)|0o12,(0o173<<5)|0o12,(0o16<<5)|0o12,(0o12<<5)|0o12,0o10]
 for i,w in enumerate(instructions):
  if (0,0,0,i) in original:raise ValueError('Diagnostic overlaps source image')
  words[0,0,0,i]=w
 write_tsv(path,words);actual=read_tsv(path)
 if any(actual.get(k)!=v for k,v in original.items()):raise ValueError('Archived word changed')
 return dict(preserved_archived_words=len(original),diagnostic_words=len(instructions),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
def exercise(command,step,drain,state):
 p=IuCommandReceiver(configuration());command('interrupt_enable',0,1);command('wire_enable',0,0);command('input',0o72,(1<<25)-1);command('input',0o173,0)
 checks=[];seen=[]
 def check(name,condition):
  checks.append(dict(name=name,passed=bool(condition)))
  if not condition:raise ValueError('Command receiver mismatch: '+name)
 def advance_to(t):
  while p.seconds<t-1e-9:p.advance(min(t,p.seconds+.02))
 def tick():
  step();frames=drain()
  for f in frames:
   if f['address'] in (0o16,0o12):advance_to(f['cycle']*168/2048000);p.output(f['address'],f['value'],p.seconds)
   elif f['address'] in (0o24,0o20):seen.append((f['address'],f['value']))
  advance_to(state()['cycles']*168/2048000)
  for item in p.drain_inputs():
   if item['command']=='input':command('input',item['port'],item['value'])
   elif item['command']=='input_bit':command('input_bit',item['port']|(item['bit']<<9),item['level'])
   else:command('interrupt_source',item['bit'],item['level'])
 check('disabled-rejects',not p.receive(123,True,0));p.command(0o26,0);check('enabled-accepts',p.receive(123,True,0))
 for _ in range(10):tick()
 check('actual-PIO043-read', (0o24,123) in seen);check('actual-mode-contact-read',any(a==0o20 and v&8 for a,v in seen));check('held-interrupt',bool(state()['interrupt_lines']['sources']&(1<<21)));check('latched-no-overwrite',not p.receive(456,False,p.seconds))
 command('input',0o173,1<<13);tick();check('actual-reset-clears',not p.latched and not state()['interrupt_lines']['sources']&(1<<21));command('input',0o173,0);seen.clear();tick();check('cleared-readback', (0o24,0) in seen)
 check('fresh-word-after-reset',p.receive(456,False,p.seconds));seen.clear()
 for _ in range(10):tick()
 check('fresh-data-readback',(0o24,456) in seen);check('two-delivered',p.accepted==2)
 return dict(passed=all(c['passed'] for c in checks),checks=checks,receiver=p.snapshot(),cycles=state()['cycles'])
def native(profile):
 c=Computer('AS512')
 if c.lib.cpu_load(str(Path(profile).with_suffix('')).encode()):raise ValueError('Load failed')
 def command(action,address,value):
  if action=='input':return c.command(dict(command=action,channel=address,value=value))
  if action=='input_bit':return c.command(dict(command=action,channel=address&511,bit=address>>9,level=value))
  if action in ('interrupt_enable','wire_enable'):return c.command(dict(command=action))
  return c.command(dict(command=action,bit=address,level=value))
 return exercise(command,lambda:c.advance(.02,ceil_boundary=True),lambda:c.command(dict(command='wire_drain'))['frames'],c.status)
