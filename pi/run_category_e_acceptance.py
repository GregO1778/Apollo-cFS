"""Supervised browser/cFS operational envelope and process-failure acceptance."""
import argparse,json,os,signal,subprocess,sys,threading,time,urllib.request,uuid
from pathlib import Path

def request(url,payload=None):
 req=urllib.request.Request(url,None if payload is None else json.dumps(payload).encode(),{'Content-Type':'application/json'})
 with urllib.request.urlopen(req,timeout=600) as response:return json.load(response)

def start(runtime,directory,port):
 directory.mkdir(parents=True,exist_ok=False)
 log=(directory/'supervisor.log').open('w')
 process=subprocess.Popen([sys.executable,str(Path(__file__).with_name('cfs_console_service.py')),
    '--runtime',str(runtime),'--output',str(directory/'service'),'--port',str(port)],stdout=log,stderr=subprocess.STDOUT)
 deadline=time.monotonic()+60
 try:
  while time.monotonic()<deadline:
   if process.poll() is not None:raise RuntimeError('Supervisor startup failed')
   path=directory/'service/status.json'
   if path.exists():
    state=json.loads(path.read_text())
    if state.get('status')=='ready':return process,log,state
   time.sleep(.1)
  raise TimeoutError('Supervisor readiness timeout')
 except:
  process.terminate();process.wait(timeout=45);log.close();raise

def finish(process,log,directory,expected_failure=False):
 if process.poll() is None:process.terminate()
 process.wait(timeout=45);log.close()
 status=json.loads((directory/'service/status.json').read_text())
 assert all(not Path('/proc/'+str(status[key])).exists() for key in ('core_pid','browser_pid')),'Companion still alive'
 assert (process.returncode!=0 if expected_failure else process.returncode==0),(process.returncode,status)
 return status

def execute(runtime,output,port=8096):
 runtime=Path(runtime).resolve();output=Path(output);output.mkdir(parents=True,exist_ok=False)
 result=dict(passed=False,scope='verified cFS/browser operation',historical_mission_validated=False,hard_real_time_supported=False)
 process=log=None
 try:
  directory=output/'operational';process,log,status=start(runtime,directory,port)
  url='http://127.0.0.1:'+str(port)
  samples=[];stop=threading.Event()
  def sample():
   while not stop.is_set():
    row=dict(monotonic=time.monotonic())
    try:
     for line in Path('/proc/'+str(status['core_pid'])+'/status').read_text().splitlines():
      key,_,value=line.partition(':')
      if key in ('VmRSS','VmHWM','VmStk','Threads'):row[key]=value.strip()
    except OSError as error:row['error']=str(error)
    samples.append(row);stop.wait(.5)
  thread=threading.Thread(target=sample,daemon=True);thread.start()
  def call(name,**kw):
   state=request(url+'/api/state')
   reply=request(url+'/api/command',dict(command=name,revision=state['revision'],session_id=state['session_id'],request_id=str(uuid.uuid4()),**kw))
   assert reply['ok'],reply.get('error')
   return reply['state']
  try:
   initial=request(url+'/api/state')
   state=call('run',seconds=30,wall_seconds=180,pace=True)
   assert state['last_run']['status']=='completed'
   result['uncoupled_paced']=state['last_run']
   config=json.loads((Path(__file__).parent/'scenarios/radar-response-bench.json').read_text())
   config['body_rate_rad_s']=[.0001,.0002,.0003]
   config['rigid_body']['external_body_torque_nm']=[0,0,0]
   call('vehicle',configuration=config);call('navigation');call('attitude')
   before=request(url+'/api/state')
   state=call('run',seconds=60,wall_seconds=240,pace=True)
   assert state['last_run']['status']=='completed'
   assert state['sequence']==4500 and state['all_computers_paused']
   assert all(c['step_sequence']==4500 and c['rejected_commands']==0 for c in state['computers'].values())
   result['coupled_paced']=state['last_run']
   result['scheduler_ticks_observed']={n:state['computers'][n]['scheduler_ticks']-before['computers'][n]['scheduler_ticks'] for n in state['computers']}
   result['nominal_transport']=state['transport']
   assert state['transport']['commands_sent']==state['transport']['commands_confirmed']
   assert not state['transport']['recent_failures']
   checkpoint=request(url+'/api/checkpoint.json')
   (directory/'checkpoint.json').write_text(json.dumps(checkpoint,indent=2))
   old_session=state['session_id'];reset=call('reset_fleet')
   assert reset['session_id']!=old_session and reset['controller_id']==initial['controller_id']
   time.sleep(2)
   assert process.poll() is None,'Supervisor rejected the engine-only reload'
   restored=call('restore_checkpoint',checkpoint=checkpoint)
   assert restored['checkpoint']['last_restore']['status']=='verified'
   assert restored['sequence']==4500 and restored['vehicle']==state['vehicle']
   result['supervised_restore_verified']=True
   (directory/'restored-state.json').write_text(json.dumps(restored,indent=2))
  finally:
   stop.set();thread.join(timeout=2)
   (directory/'resource-samples.json').write_text(json.dumps(samples,indent=2))
  result['resource_samples']=len(samples)
  result['peak_rss_kib']=max(int(s['VmRSS'].split()[0]) for s in samples if 'VmRSS' in s)
  result['stack_measurement_note']='VmStk is process-reported mapping, not per-task stack high-water usage; no hard-real-time or flight stack margin is qualified.'
  result['clean_shutdown']=finish(process,log,directory);process=log=None
  result['process_failures']={}
  for target in ('browser_pid','core_pid'):
   directory=output/target;process,log,status=start(runtime,directory,port)
   pid=status[target];fd=os.pidfd_open(pid)
   try:
    cmdline=Path('/proc/'+str(pid)+'/cmdline').read_bytes()
    assert (b'cfs_browser.py' if target=='browser_pid' else b'core-cpu1') in cmdline
    signal.pidfd_send_signal(fd,signal.SIGTERM)
   finally:os.close(fd)
   process.wait(timeout=45)
   result['process_failures'][target]=finish(process,log,directory,True);process=log=None
  result['passed']=True
 except Exception as error:result['error']=str(error)
 finally:
  if process:
   try:finish(process,log,directory)
   except Exception as error:result['cleanup_error']=str(error)
  (output/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
 return result

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);p.add_argument('--port',type=int,default=8096);a=p.parse_args()
 result=execute(a.runtime,a.output,a.port);print(json.dumps(result),flush=True);raise SystemExit(0 if result['passed'] else 1)
