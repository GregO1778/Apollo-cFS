"""Real LVDC PIO instruction diagnostic; synthetic image, not an AS-512 flight."""
import argparse,json,tempfile,hashlib
from pathlib import Path
from original.lvdc_image import write_tsv
from original_runtime import Computer
from lvda_switch_selector import SHIFT,READ
STAGE=0o10000<<SHIFT
def write_image(path):
 # CLA constants; PIO stage/address; PIO feedback and echo; held READ; reset;
 # complemented address; feedback and echo; READ; reset; idle TRA.
 code=[(0o17,0o100),(0o12,0o36),(0o12,0o77),(0o12,0o50),
       (0o17,0o101),(0o12,0o36),(0o12,0o36),(0o17,0o102),(0o12,0o36),
       (0o17,0o103),(0o12,0o36),(0o12,0o77),(0o12,0o50),
       (0o17,0o101),(0o12,0o36),(0o17,0o102),(0o12,0o36),(0o10,17)]
 memory={(0,0,0,i):op|(operand<<5) for i,(op,operand) in enumerate(code)}
 for address,value in [(0o100,STAGE|(31<<SHIFT)),(0o101,READ|STAGE),(0o102,0),(0o103,STAGE|((73^255)<<SHIFT))]:
  memory[0,0,2,address]=value
 write_tsv(path,memory)
 text=Path(path).read_text();Path(path).write_text(text.replace(text.splitlines()[0],'# SYNTHETIC LVDC SELECTOR DIAGNOSTIC; NOT AS-512 FLIGHT SOFTWARE',1))
 return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def native():
 c=Computer('AS512')
 with tempfile.TemporaryDirectory() as directory:
  base=Path(directory)/'selector';digest=write_image(str(base)+'.tsv')
  if c.lib.cpu_load(str(base).encode()):raise ValueError('Diagnostic load failed')
  c.command(dict(command='selector_enable',powered_stage_mask=STAGE));c.command(dict(command='wire_enable'))
  c.advance(.02,ceil_boundary=True)
  state=c.status();frames=c.command(dict(command='wire_drain'))['frames'];events=c.command(dict(command='selector_drain'))['events']
  assert [(e['address'],e['complemented']) for e in events]==[(31,False),(73,True)]
  assert all(e['stage_mask']==STAGE for e in events)
  assert [f['value'] for f in frames if f['address']==0o50]==[(31^255)<<SHIFT,73<<SHIFT]
  assert state['selector']['executed_commands']==2 and not state['selector']['fault']
  return dict(passed=True,diagnostic_sha256=digest,frames=frames,events=events,state=state,full_launch_validated=False,flight_calibration_verified=False)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 a.output.write_text(json.dumps(native(),indent=2)+'\n',encoding='utf-8')
 print('PASS: original PIO feedback, normal/complemented commands, held-read suppression and reset')
