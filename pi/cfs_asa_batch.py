"""Pipeline ASA sensor packets only while the original AGS remains paused.

Every packet retains its individual cFS command, queue acknowledgement and
applied-operation confirmation. Missing/reordered confirmations fail closed;
there are no retries, omitted zero packets or changed computer steps.
"""
import copy,json
from original_cfs_client import encode
from cfs_vehicle import confirm_command

def deliver(bridge,acceleration,gyro):
 if not isinstance(acceleration,(list,tuple)) or len(acceleration)!=3 or any(type(x) is not int or not -131072<=x<=131071 for x in acceleration):raise ValueError('Three signed ASA acceleration counts required')
 if not isinstance(gyro,(list,tuple)) or len(gyro) not in (0,3) or any(type(x) is not int or not 0<=x<4096 for x in gyro):raise ValueError('Three unsigned ASA gyro counts or no gyro source required')
 if bridge.request is not None or bridge.failures:raise ValueError('Idle healthy exclusive bridge required')
 before=copy.deepcopy(bridge.states['AGS'])
 if before['paused']!=1 or before['fault']:raise ValueError('Paused healthy original AGS required')
 packets=list(zip((0o14,0o15,0o16),(x&0o777777 for x in acceleration)))+list(zip((0o13,0o11,0o12),gyro))
 bridge.request=dict(computer='AGS',action='asa_packet_batch',packets=packets,prior_command_count=before['command_count'])
 confirmed=0;prior=before
 try:
  def applied():
   nonlocal confirmed,prior
   state=bridge.states['AGS'];count=state['command_count']
   if count<prior['command_count']:raise ValueError('AGS acknowledgement counter regressed')
   if count==prior['command_count']:return False
   if confirmed>=len(packets) or count!=prior['command_count']+1:raise ValueError('Missing or unexpected ASA applied-operation confirmation')
   address,value=packets[confirmed];confirm_command(prior,state,'ags_packet',address,value)
   if state['paused']!=1 or state['fault'] or state['cycles']!=before['cycles'] or state['step_sequence']!=before['step_sequence']:raise ValueError('AGS execution advanced during paused sensor delivery')
   prior=copy.deepcopy(state);confirmed+=1;bridge.confirmed+=1
   return confirmed==chunk_end
  # The deployed cFE subscriptions use a four-message per-ID limit. Leave
  # room for periodic telemetry: at most two sensor commands are outstanding.
  # A full six-packet burst was rejected by the strict receipt checks and is
  # retained as failed evidence; do not silently accept a counter jump.
  for offset in range(0,len(packets),2):
   chunk=packets[offset:offset+2];chunk_end=offset+len(chunk)
   bridge.phase='ASA batch send'
   for address,value in chunk:bridge.commands.send(encode('AGS','ags_packet',address,value));bridge.sent+=1
   bridge.phase='ASA batch bus acknowledgement'
   for _ in chunk:
    if json.loads(bridge.commands.recv(1024)).get('queued_on_bus') is not True:raise ValueError('ASA packet not queued')
   bridge.phase='ASA batch applied confirmations';bridge.wait(applied)
 except Exception as error:bridge._failure(error);raise
 finally:bridge.request=None;bridge.phase='idle'
