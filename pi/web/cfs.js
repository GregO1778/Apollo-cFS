'use strict';

const $=id=>document.getElementById(id);let state=null,working=false,running=false,polling=false;

function notice(s,bad=false){$('notice').textContent=s;$('notice').className=bad?'error':'';}

function dsky(relays){

 const digits={0:' ',21:'0',3:'1',25:'2',27:'3',15:'4',30:'5',28:'6',19:'7',29:'8',31:'9'};

 const pair=n=>(digits[(relays[n]>>5)&31]??'?')+(digits[relays[n]&31]??'?');const sign=(p,m)=>(relays[p]&1024)?'+':(relays[m]&1024)?'-':' ';

 return ['Program '+pair(11)+' · Verb '+pair(10)+' · Noun '+pair(9),sign(7,6)+pair(8)[1]+pair(7)+pair(6),sign(5,4)+pair(5)+pair(4)+pair(3)[0],sign(2,1)+pair(3)[1]+pair(2)+pair(1)];

}

function render(s){state=s;$('connection').textContent=s.connected?'Connected · original cFS engines':'Not connected';$('time').textContent=s.seconds.toFixed(2)+' s';$('paused').textContent=s.busy?'Executing requested interval':s.all_computers_paused?'Confirmed paused':'Pause not confirmed';$('age').textContent=s.telemetry_age_seconds==null?'Unavailable':s.telemetry_age_seconds.toFixed(1)+' s';

 const recovery=s.recovery;$('recovery').hidden=!recovery;
 if(recovery){const observed=Object.entries(recovery.observed_before_pause||{}).map(([n,c])=>n+' step '+c.step_sequence).join(' · ');$('recovery-status').textContent='Last complete interval: '+recovery.last_complete_sequence+'. '+observed+'. '+(recovery.pause_confirmed?'Pause confirmed; continuation remains blocked.':'Pause is unconfirmed; execution state is uncertain.')+(s.recovery_evidence_error?' Automatic record saving failed; download the record now.':'');}
 const enabled=s.connected&&!s.fault&&!s.closed;for(const id of ['step','second','run','navigation','attitude','separate','procedure','input','vehicle','vehicle-custom'])$(id).disabled=!enabled||s.busy||working;

 $('connect').disabled=s.connected||!!s.recovery||s.busy||working;$('disconnect').disabled=!s.connected||s.busy||working;$('pause').disabled=!s.connected;

 $('vehicle').disabled=$('vehicle-custom').disabled=!enabled||!!s.vehicle||s.busy||working;$('navigation').disabled=!enabled||!!s.navigation||s.busy||working;$('attitude').disabled=!enabled||!s.vehicle||s.vehicle.seconds>0||!s.navigation||!!s.attitude_cdu||s.busy||working;$('separate').disabled=!enabled||!s.vehicle?.attached_mass_kg||s.busy||working;

 const ags=s.computers.AGS?.state;const digits=ags?.deda_digits;const digit=x=>Number.isInteger(x)&&x>=0&&x<=9?String(x):' ';
 $('deda-display').textContent=ags?.deda_updates&&digits?.length===9?'FP8 display: '+digits.slice(0,3).map(digit).join('')+' '+(digits[3]===0?'+':digits[3]===1?'-':' ')+digits.slice(4).map(digit).join('')+' · '+ags.deda_updates+' output digits':'No FP8 display output.';
 const deda=s.last_deda;$('deda-status').textContent=deda?deda.operation+': '+(deda.complete?'sequence completed':deda.cancelled?'cancelled':'incomplete')+' · '+(deda.release_confirmed?'keys released':'release not confirmed'):'No DEDA request sent.';
 for(const id of ['deda-read','deda-enter','deda-clear','deda-hold'])$(id).disabled=!enabled||!digits||s.busy||working;
 const run=s.last_run;$('run-status').textContent=run?'Run '+run.status+': '+(run.completed_intervals/50).toFixed(2)+' / '+run.requested_seconds+' simulation seconds; '+run.wall_seconds.toFixed(2)+' wall seconds; '+run.intervals_over_20ms+' intervals took over 20 ms.'+(run.paced?' '+run.late_intervals+' paced deadlines were late.':'')+' Real-time performance is not qualified.':'No sustained run requested.';
 const key=s.last_key;$('key-status').textContent=key?key.computer+' '+key.key+': '+(key.complete?'completed':key.cancelled?'cancelled':'incomplete')+' · '+(key.release_confirmed?'release confirmed':'release not confirmed'):'No key sent.';
 for(const b of $('keys').children)b.disabled=!enabled||s.busy||working;

 $('computers').replaceChildren();for(const [n,c] of ['LM','CM','AGS','LVDC'].filter(n=>s.computers[n]).map(n=>[n,s.computers[n]])){const d=document.createElement('div');d.className='computer';const h=document.createElement('h3');h.textContent={LM:'LM AGC',CM:'CM AGC',AGS:'AGS',LVDC:'Saturn V LVDC'}[n];d.append(h);for(const line of ['Cycles: '+c.cycles.toLocaleString(),'Commands confirmed: '+c.command_count,'Rejected: '+c.rejected_commands,'Step: '+c.step_sequence,...(typeof c.state.standby==='number'?['Standby: '+(c.state.standby?'active':'inactive')]:[]),...(c.state.relays?dsky(c.state.relays):[])]){const p=document.createElement('p');p.textContent=line;d.append(p);}$('computers').append(d);}

 const mount=s.vehicle?.propulsion_attachment;
 const released=s.vehicle?.released_body;
 $('vehicle-state').textContent=s.vehicle?`Altitude ${s.vehicle.altitude_m.toFixed(1)} m · ${mount?'retained fuel':'fuel'} ${s.vehicle.fuel_kg.toFixed(1)} kg · attached mass ${s.vehicle.attached_mass_kg.toFixed(1)} kg · navigation ${s.navigation?'connected':'not connected'}${mount?` · ${mount.connected?'attached':'released'} stage fuel ${mount.stage_fuel_kg.toFixed(3)} kg · ${mount.connected?'descent propulsion connected':(mount.ascent_engine_available?'descent propulsion disconnected; ascent engine configured':'descent propulsion disconnected; ascent engine not configured')}`:''}`:'No spacecraft model attached.';

 if(released)$('vehicle-state').textContent+=released.terminal?` · released stage reached surface at ${released.impact.seconds.toFixed(4)} s, incoming speed ${released.impact.speed_m_s.toFixed(2)} m/s; propagation ended`:` · released stage altitude ${released.altitude_m.toFixed(1)} m`;
 for(const id of ['control-pgns','control-ags','throttle-auto','engine-arm','engine-disarm','gimbal-enable','gimbal-disable'])$(id).disabled=!enabled||s.busy||working;
 const lm=s.computers?.LM?.state,rcs=s.vehicle?.rcs,dps=s.vehicle?.descent_engine,aps=s.vehicle?.ascent_engine,ascentActive=!!aps&&!!mount&&!mount.connected;
 $('propulsion-state').textContent=lm?`Control switch: ${(lm.channel30&512)?'AGS':'PGNS'} · arm signal: ${(lm.channel30&4)?'disarmed':'armed'} · ${ascentActive?'ascent':dps?'descent':'ascent'} engine: ${s.vehicle?.engine_on?'producing thrust':'off'} · model authority: ${ascentActive?aps.control:s.vehicle?.main_engine_control??'no vehicle'}${dps&&!ascentActive?` · throttle command ${(100*dps.command_fraction).toFixed(1)}% · response ${(100*dps.response_fraction).toFixed(1)}% · average thrust ${dps.average_thrust_n.toFixed(1)} N · test parameters, flight calibration unverified`:''}${aps?` · ascent ${ascentActive?(aps.connected?(aps.command_acquired?'command acquired':'waiting for off then on command'):'control selection disconnected'):'locked until stage release'} · ascent thrust ${aps.average_thrust_n.toFixed(1)} N · ascent fuel used ${aps.burned_kg.toFixed(3)} kg · synthetic response, calibration unverified`:''}${lm.throttle?` · throttle pulses +${lm.throttle.positive} / −${lm.throttle.negative}`:''}${rcs?` · RCS fuel ${rcs.fuel_kg.toFixed(3)} kg · active jet commands ${rcs.jets.filter(j=>j.commanded).length}${rcs.jets.some(j=>'crew_disable_bit' in j)?` · crew-isolated jets ${rcs.jets.filter(j=>j.crew_disabled===true).length} / ${rcs.jets.filter(j=>'crew_disable_bit' in j).length} contact-wired`:''}`:' · no RCS model attached'}`:'No connected computer telemetry.';

 const gimbal=s.vehicle?.descent_gimbal;
 $('gimbal-state').textContent=gimbal?`Gimbal pitch ${(gimbal.angles_rad[0]*180/Math.PI).toFixed(2)}Â° · roll ${(gimbal.angles_rad[1]*180/Math.PI).toFixed(2)}Â° · ${mount&&!mount.connected?'disconnected':gimbal.inhibited?'drive inhibited':'drive enabled'} · ${gimbal.at_stop.some(Boolean)?'at travel limit':'within travel limits'} · test geometry, flight calibration unverified`:'No gimbal model attached.';

 const cp=s.checkpoint;
 $('fleet-reset').disabled=!s.connected||!s.checkpoint_restore_supported||s.busy||working;
 $('checkpoint-save').hidden=!cp?.available||s.busy||working;
 $('checkpoint-restore').disabled=!cp?.available||s.sequence!==0||cp.operations!==0||s.busy||working;
 $('checkpoint-status').textContent=cp?.last_restore?'Restore '+cp.last_restore.status+': '+cp.last_restore.completed_operations+' / '+cp.last_restore.total_operations+' operations verified.':cp?.available?'Replay checkpoint available; '+cp.operations+' operations recorded.':cp?.reason||'Checkpoint unavailable.';
 const wire=s.wire_recording;
 $('wire-start').disabled=!enabled||s.busy||working||s.sequence!==0||!!wire||!s.checkpoint_restore_supported;
 $('wire-stop').disabled=!s.connected||s.busy||working||!wire?.active;
 $('wire-download').hidden=!wire||!wire.complete;
 $('wire-budget').disabled=!!wire||working;
 $('wire-status').textContent=wire?`${wire.active?'Capturing':wire.complete?'Reconciled':'Incomplete'} � ${Object.entries(wire.frames).map(([n,v])=>n+': '+v+' frames').join(' � ')}${wire.error?' � '+wire.error:''}`:'No raw capture started. Start with pristine identified engines.';
 const recording=s.recording;
 $('record-start').disabled=!enabled||s.busy||working||!!recording?.active;
 $('record-stop').disabled=!s.connected||s.busy||working||!recording?.active;
 $('record-download').hidden=!recording||recording.active;
 $('record-status').textContent=recording?`${recording.active?'Recording':recording.complete?'Saved':'Incomplete'} · ${recording.records} records · ${(recording.bytes/1048576).toFixed(2)} MB${recording.error?' · '+recording.error:''}`:'No recording started.';

 const p=s.last_procedure;$('procedure-state').textContent=p?`${p.name}: ${p.passed?'passed':p.cancelled?'cancelled':'in progress or stopped'} · ${p.events_applied} inputs · ${p.checks.length} checks`:'No procedure has run.';

 if(s.fault){running=false;$('run').textContent='Run together';notice(s.fault,true);}

}

async function refresh(){if(polling)return;polling=true;try{const r=await fetch('/api/state');if(!r.ok)throw Error('Telemetry request failed');render(await r.json());}catch(e){running=false;notice('Connection unavailable. Execution and pause status are uncertain; refresh before sending another command.',true);$('paused').textContent='Unknown';}finally{polling=false;}}

async function command(command,extra={}){if(!state)throw Error('Wait for console status');const c={command,...extra,revision:state.revision,session_id:state.session_id,request_id:crypto.randomUUID()};const r=await fetch('/api/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(c)});const result=await r.json();if(result.state)render(result.state);if(!r.ok||result.ok===false)throw Error(result.error||'Command failed');return result;}

async function action(fn){if(working)return;working=true;running=false;$('run').textContent='Run together';if(state)render(state);try{await fn();notice('Operation confirmed by cFS telemetry.');}catch(e){notice(e.message+' No automatic retry was sent.',true);await refresh();}finally{working=false;if(state)render(state);}}

async function file(id){const f=$(id).files[0];if(!f)throw Error('Choose a JSON file first');if(f.size>1000000)throw Error('File exceeds one MB');return JSON.parse(await f.text());}

$('connect').onclick=()=>action(()=>command('connect'));$('disconnect').onclick=()=>action(()=>command('disconnect'));

$('step').onclick=()=>action(()=>command('step',{seconds:.02}));$('second').onclick=()=>action(()=>command('step',{seconds:1}));

$('pause').onclick=async()=>{running=false;$('run').textContent='Run together';try{const r=await fetch('/api/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({command:'pause_request'})});const x=await r.json();if(x.state)render(x.state);notice(x.state?.busy?'Pause requested; waiting for the current interval to finish.':x.state?.all_computers_paused?'All four computers confirmed paused.':'Pause is not confirmed.',!x.state?.busy&&!x.state?.all_computers_paused);}catch{notice('Pause request failed. Pause is not confirmed.',true);}};

$('run').onclick=()=>action(()=>command('run',{seconds:Number($('run-seconds').value),wall_seconds:300,pace:$('run-paced').checked}));

$('vehicle').onclick=()=>action(async()=>command('vehicle',{configuration:await(await fetch('/api/example')).json()}));$('vehicle-custom').onclick=()=>action(async()=>command('vehicle',{configuration:await file('vehicle-file')}));

$('navigation').onclick=()=>action(()=>command('navigation'));$('attitude').onclick=()=>action(()=>command('attitude'));$('separate').onclick=()=>action(()=>command('separate'));

$('procedure').onclick=()=>action(async()=>command('procedure',{procedure:await file('procedure-file')}));

$('input').onclick=()=>action(()=>command('input',{computer:$('computer').value,action:$('action').value,address:Number($('address').value),value:Number($('value').value)}));

const keys=['VERB','NOUN','ENTER','RSET','CLR','KEY REL','PRO','+','-','0','1','2','3','4','5','6','7','8','9'];
for(const key of keys){const b=document.createElement('button');b.textContent=key;b.onclick=()=>action(()=>command('key',{computer:$('dsky-target').value,key,...(key==='PRO'?{hold_seconds:Number($('pro-hold').value)}:{})}));$('keys').append(b);}

setInterval(refresh,1000);refresh();


$('wire-start').onclick=()=>action(()=>command('wire_record_start',{max_bytes:Number($('wire-budget').value)*1048576,segment_bytes:Math.min(64,Number($('wire-budget').value))*1048576}));
$('wire-stop').onclick=()=>action(()=>command('wire_record_stop'));
$('record-start').onclick=()=>action(()=>command('record_start'));
$('record-stop').onclick=()=>action(()=>command('record_stop'));

for(const [id,bit,value] of [['control-pgns',9,0],['control-ags',9,1],['throttle-auto',4,0],['engine-arm',2,0],['engine-disarm',2,1]])$(id).onclick=()=>action(()=>command('input',{computer:'LM',action:'input_bit',address:(bit<<9)|24,value}));

for(const [id,value] of [['gimbal-enable',1],['gimbal-disable',0]])$(id).onclick=()=>action(()=>command('input',{computer:'LM',action:'input_bit',address:(8<<9)|26,value}));

for(const operation of ['read','enter','clear','hold'])$('deda-'+operation).onclick=()=>action(()=>{const extra={operation};if(operation==='read'||operation==='enter')extra.address=$('deda-address').value;if(operation==='enter')extra.value=$('deda-value').value;return command('deda',extra);});

$('checkpoint-restore').onclick=()=>action(async()=>command('restore_checkpoint',{checkpoint:await file('checkpoint-file')}));

$('fleet-reset').onclick=()=>action(()=>command('reset_fleet'));
