"""Instruction-boundary AS-512 selector feedback bench; no launch dynamics."""
import argparse,hashlib,json
from pathlib import Path
from lvda_switch_selector import SwitchSelector,STAGE_MASK,FEEDBACK_PORT
from original_runtime import Computer

def run(instructions=5000,powered_stage_mask=STAGE_MASK):
 if type(instructions) is not int or not 1<=instructions<=1000000:raise ValueError('Instruction count must be 1..1000000')
 selector=SwitchSelector(powered_stage_mask)
 computer=Computer('AS512');computer.command(dict(command='wire_enable'))
 trace=[];events=[]
 for _ in range(instructions):
  if computer.lib.cpu_step(1):raise RuntimeError('Original LVDC execution failed')
  # cpu_step(1) executes one instruction, including any multi-cycle duration.
  # Deliver feedback before the next instruction, not at a 20 ms fleet barrier.
  for frame in computer.command(dict(command='wire_drain'))['frames']:
   selector.consume(frame);trace.append(frame)
   old=computer.lib.cpu_input_read(FEEDBACK_PORT)
   if old<0 or computer.lib.cpu_input(FEEDBACK_PORT,selector.feedback(old)):raise RuntimeError('LVDA feedback delivery failed')
  events.extend(selector.drain())
 return dict(passed=True,profile='AS-512 instruction-boundary logical selector feedback bench',
             instructions=instructions,cycles=computer.lib.cpu_cycles(),outputs=trace,selector_events=events,selector=selector.snapshot(),
             flight_image_sha256=hashlib.sha256(Path(computer.image_path.decode()+'.tsv').read_bytes()).hexdigest(),
             feedback_delivery='before next original instruction; zero-delay logical model',
             physical_stage_functions_connected=False,flight_timing_verified=False,full_launch_validated=False)
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--instructions',type=int,default=5000);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 result=run(a.instructions);a.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
 print('PASS:',result['instructions'],'original instructions;',len(result['outputs']),'outputs;',len(result['selector_events']),'selector events')
