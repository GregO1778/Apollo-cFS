'use strict';
const $=id=>document.getElementById(id);
let state={loaded:false},busy=false,running=false;
const names={Luminary210:'LM AGC',Artemis072:'CM AGC',FP8:'Abort Guidance System',AS512:'Saturn V LVDC'};
function notice(text,error=false){$('notice').textContent=text;$('notice').classList.toggle('error',error);}
function stop(){running=false;$('fleet-run').textContent='Run together';$('fleet-mode').textContent='PAUSED';}
function row(parent,label,value){const r=document.createElement('div');r.className='healthrow';const l=document.createElement('span');l.textContent=label;const v=document.createElement('b');v.textContent=value;r.append(l,v);parent.appendChild(r);}
function inputLabel(c){if(c.command==='separate_stage')return 'Scenario stage separation';if(c.command==='shared_cdu')return 'Shared CDU '+c.axis.toUpperCase()+' '+c.counts+' pulses';if(c.command==='deda_buffer')return 'DEDA '+c.digits;if(c.command==='ags_signal')return 'AGS '+c.signal+' '+c.value;if(c.command==='sensor')return c.sensor.toUpperCase()+' '+c.axis.toUpperCase()+' '+c.counts+' pulses';return 'port '+c.channel.toString(8)+' = '+c.value.toString(8);}
function render(s){
 if(s.vehicle){const r=s.vehicle.configuration.radar;$('target-enabled').checked=r?.target_motion==='spherical_gravity';if(r?.target_motion==='spherical_gravity'){$('target-offset').value=r.target_position_m[0];$('target-speed').value=r.target_velocity_m_s?.[0]??0;$('target-cone').value=r.rendezvous_acquisition?.capture_half_angle_deg??'';$('target-dwell').value=r.rendezvous_acquisition?.acquisition_seconds??'';}}
 for(const id of ['target-enabled','target-offset','target-speed','target-cone','target-dwell'])$(id).disabled=!!s.vehicle;
 state=s;$('shared-time').textContent=s.seconds.toFixed(6)+' s';
 $('connect-navigation').disabled=!s.loaded||!!s.fault||s.seconds!==0||!!s.navigation||s.pending.length>0;
 $('connect-attitude').disabled=!('attitude_cdu' in s)||!s.vehicle||!s.navigation||!!s.attitude_cdu||!!s.fault||s.seconds!==0||s.pending.length>0;
 $('angle-demo').disabled=!('attitude_cdu' in s)||!s.loaded||!!s.vehicle||!!s.navigation||!!s.fault||s.seconds!==0||s.pending.length>0;
 $('attitude-state').textContent=s.attitude_cdu?('Delivered X / Y / Z counts: '+s.attitude_cdu.delivered_counts.join(' / ')+' | Recovery: '+(s.attitude_cdu.reacquiring?'in progress':'not pending')+' | Flight alignment unvalidated'):('attitude_cdu' in s?'Automatic angles not connected':'Restart the updated backend to enable automatic angles');
 $('navigation-receive').disabled=!s.navigation||!!s.fault||s.pending.length>0;
 $('cdu-zero').disabled=!s.navigation||!!s.fault||s.pending.length>0;
 $('cdu-zero-state').textContent=s.cdu_zero?('Common zero resets delivered: '+s.cdu_zero.assertions_delivered+(s.attitude_cdu?(' | Automatic angle source: '+(s.attitude_cdu.reacquiring?'recovering':'tracking')+' | Recoveries: '+s.attitude_cdu.functional_recoveries):' | Automatic angle source not connected')):'Common zero not connected';
 $('navigation-state').textContent=s.navigation?('Transmitted '+s.navigation.transmitted+' · Accepted '+s.navigation.accepted+' · Blocked while unread '+s.navigation.blocked_while_unread+' · Pending '+s.navigation.pending):'Not connected';
 $('connect-vehicle').disabled=!s.loaded||!!s.fault||s.seconds!==0||!!s.vehicle||s.pending.length>0;
 $('separate-stage').disabled=!s.vehicle||!s.vehicle.attached_mass_kg||!!s.fault||s.pending.some(e=>e.program==='VEHICLE');
 $('schedule-stage').disabled=$('separate-stage').disabled;
 const vehicle=$('vehicle-state');vehicle.replaceChildren();
 if(s.vehicle){const v=s.vehicle;row(vehicle,'Altitude above reference sphere',v.altitude_m.toFixed(2)+' m');row(vehicle,'Velocity in fixed test axes',v.velocity_m_s.map(x=>x.toFixed(3)).join(' / ')+' m/s');row(vehicle,'Propellant remaining',v.fuel_kg.toFixed(2)+' kg');row(vehicle,'Ascent engine',v.engine_on?'Firing':'Off');row(vehicle,'Command interlock',v.conflicting_engine_commands?'Both commands asserted — thrust inhibited':'No conflicting commands');row(vehicle,'LM accelerometer pulses',v.pipa_pulses.join(' / '));row(vehicle,'AGS accelerometer pulses, including bias',v.asa_pulses.join(' / '));}
 else vehicle.textContent='Not connected';
 if(s.vehicle){row(vehicle,'Body-axis ground range',s.vehicle.ideal_radar_range_m==null?'No ground return / unavailable':s.vehicle.ideal_radar_range_m.toFixed(2)+' m');row(vehicle,'Radar delivery',s.vehicle.radar_connected_to_agc?'Automatic ideal echoes':'Unavailable — restart updated server');row(vehicle,'Attached stage mass',(s.vehicle.attached_mass_kg??0).toFixed(2)+' kg');}
 if(s.vehicle?.released_body){const b=s.vehicle.released_body;row(vehicle,'Released stage altitude',b.altitude_m.toFixed(2)+' m');row(vehicle,'Distance from retained spacecraft',Math.hypot(...b.position_m.map((x,i)=>x-s.vehicle.position_m[i])).toFixed(3)+' m');row(vehicle,'Released stage model','Unpowered point mass; impact unmodeled');}
 if(s.vehicle?.radar?.target_state){const r=s.vehicle.radar,t=r.target_state;row(vehicle,'Radar target sample time',t.seconds.toFixed(3)+' s');row(vehicle,'Target motion',r.target_motion);row(vehicle,'Target altitude',t.altitude_m.toFixed(2)+' m');row(vehicle,'Target velocity',t.velocity_m_s.map(x=>x.toFixed(3)).join(' / ')+' m/s');row(vehicle,'Antenna acquisition',r.rendezvous_acquisition?.locked?'Locked':'Acquiring / outside envelope');row(vehicle,'Antenna pointing error',r.rendezvous_acquisition?.pointing_error_deg==null?'No sample':r.rendezvous_acquisition.pointing_error_deg.toFixed(3)+'°');}
 const computers=Object.entries(s.computers);$('clock-error').textContent=computers.length?(Math.max(...computers.map(([,c])=>Math.abs(c.seconds-s.seconds)))*1e6).toFixed(1)+' μs':'—';
 for(const id of ['fleet-run','fleet-step','schedule-input'])$(id).disabled=!s.loaded||!!s.fault;
 if(s.fault){stop();notice(s.fault+' Restart all computers to continue.',true);$('fleet-mode').textContent='STOPPED';}
 const box=$('computers');box.replaceChildren();
 for(const [program,c] of computers){const panel=document.createElement('section');panel.className='panel';const h=document.createElement('h2');h.textContent=names[program];panel.appendChild(h);
  row(panel,'Original program',program);row(panel,'Last confirmed computer time',c.seconds.toFixed(6)+' s');row(panel,'Clock cycles',c.cycles.toLocaleString());row(panel,'Output writes',c.output_writes.toLocaleString());
  if(c.radar){row(panel,'Radar requests / missed echoes',c.radar.requests+' / '+c.radar.misses);}
  if(c.dsky){row(panel,'DSKY program / verb / noun',[c.dsky.program,c.dsky.verb,c.dsky.noun].join(' / '));row(panel,'PIPA X/Y/Z (octal)',c.sensors.pipa.map(v=>v.toString(8).padStart(5,'0')).join(' '));}
  if(c.kind==='ags')row(panel,'DEDA',c.deda_updates?c.deda_address+' '+c.deda_value:'No display output');
  if(c.pgns_initialization)row(panel,'Reference matrix status',(c.pgns_initialization.reference_matrix_valid?'Original validity flag set':'Original validity flag clear')+' · flight alignment unvalidated');
  if(c.input_ports)row(panel,'AGS angle counters',c.input_ports.slice(0,3).map(v=>v.toString(8).padStart(6,'0')).join(' / '));
  if(c.navigation_initialization)row(panel,'Navigation initialization words',c.navigation_initialization.word_count+' / 16 · flight alignment unvalidated');
  if(c.kind==='lvdc')row(panel,'Instructions',c.instructions.toLocaleString());
  box.appendChild(panel);
 }
 for(const [id,events,pending] of [['pending-inputs',s.pending,true],['delivered-inputs',s.events.slice(-12).reverse(),false]]){
  const target=$(id);target.replaceChildren();if(!events.length)target.textContent='None';
  for(const e of events){const item=document.createElement('div');item.className='telemetry-item';const label=document.createElement('span');label.textContent='#'+e.id+' · '+e.program+' · requested '+e.at.toFixed(6)+' s · '+inputLabel(e.input)+(pending?'':' · delivered '+e.actual_computer_seconds.toFixed(6)+' s');item.appendChild(label);
   if(pending){const cancel=document.createElement('button');cancel.textContent='Cancel input '+e.id;cancel.onclick=()=>action(()=>command({command:'cancel',id:e.id}));item.appendChild(cancel);}target.appendChild(item);
  }
 }
}
function targetConfiguration(){
 if(!$('target-enabled').checked)return {};
 const offset=Number($('target-offset').value),speed=Number($('target-speed').value),cone=Number($('target-cone').value),dwell=Number($('target-dwell').value);
 if(![offset,speed,cone,dwell].every(Number.isFinite)||offset<1||offset>100000||Math.abs(speed)>3000||cone<=0||cone>180||dwell<0||dwell>600)throw Error('Target settings are outside the displayed bench limits.');
 return {radar:{target_position_m:[offset,0,1747400],target_velocity_m_s:[speed,0,0],target_motion:'spherical_gravity',rendezvous_acquisition:{boresight_body:[1,0,0],capture_half_angle_deg:cone,acquisition_seconds:dwell,maximum_range_m:200000,calibration_source:'Browser bench assumptions; not flight calibration'}}};
}
async function request(c){const response=await fetch('/api/fleet/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(c)});const s=await response.json();if(!response.ok)throw Error(s.error||'Request failed');return s;}
async function command(c){const s=await request(c);render(s);return s;}
async function recover(error){stop();try{render(await (await fetch('/api/fleet/state')).json());}catch{}notice(error.message,true);}
async function action(fn){if(busy){notice('Pause all and wait for the current step to finish before changing inputs.');return;}stop();busy=true;try{await fn();}catch(e){await recover(e);}finally{busy=false;}}
$('fleet-load').onclick=()=>action(async()=>{notice('Starting four original computer processes…');await command({command:'load'});notice('All four programs loaded at time zero. Electrical links are not connected.');});
$('fleet-step').onclick=()=>action(()=>command({command:'step',seconds:1}));
 $('connect-attitude').onclick=()=>action(async()=>{await command({command:'connect_attitude_cdu'});notice('Automatic model angles connected. Use slow rotation and a zero initial angle reference.');});
 $('angle-demo').onclick=()=>action(async()=>{await command({command:'connect_vehicle',configuration:{body_rate_rad_s:[2*Math.PI/32768*5,0,0],body_rate_start_s:2}});await command({command:'connect_navigation'});await command({command:'connect_attitude_cdu'});notice('Slow rotation test connected. Advance five seconds, then run original CDU zero and advance four more seconds to observe recovery.');});
 $('connect-navigation').onclick=()=>action(async()=>{await command({command:'connect_navigation'});notice('Navigation downlink connected. AGS receive initialization and spacecraft alignment are still required.');});
 $('navigation-receive').onclick=()=>action(async()=>{await command({command:'request_navigation_receive'});notice('AGS receive request scheduled through the original DEDA procedure. Advance at least six seconds.');});
 $('cdu-zero').onclick=()=>action(async()=>{await command({command:'request_cdu_zero'});notice('Original RSET and V40 N20 scheduled. Advance four seconds to observe common zero delivery. Flight alignment remains unvalidated.');});
 $('connect-vehicle').onclick=()=>action(async()=>{const tilt=Number($('vehicle-tilt').value)*Math.PI/180;await command({command:'connect_vehicle',configuration:{...targetConfiguration(),armed:$('vehicle-armed').checked,body_to_inertial:[Math.cos(tilt/2),0,Math.sin(tilt/2),0],body_rate_rad_s:[0,Number($('vehicle-rate').value)*Math.PI/180,0],...($('stage-explicit').checked?{attached_stage:{name:'browser-configured stage',dry_mass_kg:Number($('stage-dry').value),fuel_kg:Number($('stage-fuel').value),separation_impulse_body_n_s:[Number($('stage-impulse').value),0,0],carries_landing_radar:$('stage-radar').checked}}:{attached_mass_kg:Number($('vehicle-attached').value)})}});notice('Lunar test model connected. Use multiples of 0.02 seconds for scheduled inputs. Full mission validation is pending.');});
 $('schedule-stage').onclick=()=>action(async()=>{await command({command:'schedule_stage',at:Number($('stage-time').value)});notice('Scenario separation scheduled on the shared clock.');});
 $('separate-stage').onclick=()=>action(async()=>{await command({command:'separate_stage'});notice('Stage released using the connected model configuration. Advance time to observe its motion.');});
$('fleet-run').onclick=async()=>{if(running){stop();return;}if(busy||!state.loaded||state.fault)return;running=true;$('fleet-run').textContent='Pause all';$('fleet-mode').textContent='RUNNING';while(running){busy=true;const start=performance.now();try{await command({command:'step',seconds:.1});}catch(e){await recover(e);}finally{busy=false;}await new Promise(resolve=>setTimeout(resolve,Math.max(0,100-(performance.now()-start))));}};
$('event-type').onchange=()=>{const raw=$('event-type').value==='input';$('word-fields').hidden=!raw;$('pulse-fields').hidden=raw;};
function octal(id){const s=$(id).value;if(!/^[0-7]+$/.test(s))throw Error('Use octal digits 0–7 for raw channels and words.');return parseInt(s,8);}
$('schedule-input').onclick=()=>action(async()=>{const type=$('event-type').value;const input=type==='input'?{command:'input',channel:octal('event-channel'),value:octal('event-word')}:{command:'sensor',sensor:type,axis:$('event-axis').value,counts:Number($('event-count').value)};await command({command:'schedule',program:$('event-program').value,at:Number($('event-time').value),input});notice('Input scheduled. Advance or run the computers to deliver it.');});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
fetch('/api/fleet/state').then(r=>r.json()).then(s=>{render(s);if(s.loaded&&!s.fault)notice('Synchronized bench loaded and paused.');}).catch(e=>notice(e.message,true));

// Preparing input is independent of the running browser fleet; no flight input is sent.
let navigationDownloads=[];
function clearNavigationDownloads(){
  navigationDownloads.forEach(url=>URL.revokeObjectURL(url));navigationDownloads=[];
  $('nav-downloads').hidden=true;$('nav-result').textContent='Input changed; prepare it again before downloading.';
}
$('nav-input').oninput=clearNavigationDownloads;
async function loadNavigationExample(path){
  clearNavigationDownloads();
  try{const r=await fetch(path);if(!r.ok)throw Error('Example unavailable');$('nav-input').value=await r.text();$('nav-result').textContent='Synthetic example loaded. Review and prepare it.';}
  catch(e){$('nav-result').textContent=e.message;}
}
$('nav-example').onclick=()=>loadNavigationExample('/api/navigation/example');
$('nav-transformed-example').onclick=()=>loadNavigationExample('/api/navigation/transformed-example');
$('nav-file').onchange=async()=>{
  clearNavigationDownloads();const file=$('nav-file').files[0];if(!file)return;
  if(file.size>32768){$('nav-result').textContent='Input file exceeds 32 KB.';return;}
  $('nav-input').value=await file.text();$('nav-result').textContent='Input file loaded. Review and prepare it.';
};
$('nav-prepare').onclick=async()=>{
  clearNavigationDownloads();const input=$('nav-input').value;$('nav-prepare').disabled=true;
  try{
    const r=await fetch('/api/navigation/prepare',{method:'POST',headers:{'Content-Type':'application/json'},body:input});
    const bundle=await r.json();if(!r.ok)throw Error(bundle.error||'Preparation failed');
    if($('nav-input').value!==input)throw Error('Inputs changed while preparing; prepare again.');
    for(const [id,value] of [['nav-procedure',bundle.procedure_text],['nav-proof',JSON.stringify(bundle,null,2)+'\n']]){
      const url=URL.createObjectURL(new Blob([value],{type:'application/json'}));navigationDownloads.push(url);$(id).href=url;
    }
    $('nav-downloads').hidden=false;
    $('nav-result').textContent=`Prepared LM and CM inputs with ${bundle.procedure.checks.length} storage checks over ${bundle.procedure.duration.toFixed(1)} simulation seconds. Physical alignment and historical accuracy remain unvalidated.`;
  }catch(e){$('nav-result').textContent=e.message;}
  finally{$('nav-prepare').disabled=false;}
};
