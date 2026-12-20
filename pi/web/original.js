'use strict';
const $=id=>document.getElementById(id);
let state={loaded:false},running=false,busy=false;
const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
function notice(text,error=false){$('notice').textContent=text;$('notice').classList.toggle('error',error);}
function render(s){state=s;if(!s.loaded)return;
 $('loaded').textContent=s.program_name;$('elapsed').textContent=s.seconds.toFixed(3)+' s';$('cycles').textContent=s.cycles.toLocaleString();
 $('pc').textContent=s.pc.toString(8);$('accumulator').textContent=s.a.toString(8);$('writes').textContent=s.output_writes.toLocaleString();
 $('agc-panel').hidden=s.kind!=='agc';$('ags-panel').hidden=s.kind!=='ags';$('lvdc-panel').hidden=s.kind!=='lvdc';
 $('save-checkpoint').disabled=false;$('sensor-panel').hidden=s.kind!=='agc';if(s.sensors)$('sensor-counters').textContent='PIPA X/Y/Z: '+s.sensors.pipa.map(v=>(v&32767).toString(8).padStart(5,'0')).join('  ')+'\nCDU  X/Y/Z: '+s.sensors.cdu.map(v=>(v&32767).toString(8).padStart(5,'0')).join('  ');$('run').disabled=false;$('step').disabled=false;$('lamp-test').disabled=s.kind!=='agc';
 $('engine-state').textContent=s.failure?'Emulator reported an execution fault.':s.kind==='ags'&&s.halt?'Waiting for the next 20 ms timing signal.':'Original program loaded; computer execution available.';
 if(s.dsky){for(const k of ['prog','verb','noun'])$(k).textContent=s.dsky[k==='prog'?'program':k]||'  ';s.dsky.registers.forEach((v,i)=>$('r'+(i+1)).textContent=v);
 $('opr').classList.toggle('on',!!(s.channel11&64));$('keyrel').classList.toggle('on',!!(s.channel11&16));$('comp').classList.toggle('on',!!(s.channel11&2));$('prog-alarm').classList.toggle('on',!!(s.relays[12]&256));}
 if(s.kind==='ags'){$('ags-input-status').textContent='Downlink: '+(s.downlink_ready?'ready for a word':'word awaiting FP8 read')+'\nInput ports (octal): '+s.input_ports.map(v=>v.toString(8).padStart(6,'0')).join(' ');$('deda-address-display').textContent=s.deda_updates?s.deda_address:'   ';$('deda-value-display').textContent=s.deda_updates?s.deda_value:'      ';}
 if(s.kind==='lvdc'){$('instructions').textContent=s.instructions.toLocaleString();$('lvdc-writes').textContent=s.output_writes.toLocaleString();renderTelemetry(s.telemetry||[]);}
}
async function request(c){const r=await fetch('/api/original/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(c)});const d=await r.json();if(!r.ok)throw Error(d.error||'Request failed');return d;}
function setRunning(value){running=value;$('run').textContent=running?'Pause':'Run';$('mode').textContent=running?'RUNNING':'PAUSED';}
async function action(fn){if(busy)return;setRunning(false);busy=true;try{await fn();}catch(e){notice(e.message,true);}finally{busy=false;}}
async function command(c){const s=await request(c);render(s);return s;}
$('load').onclick=()=>action(async()=>{notice('Loading original flight software…');await command({command:'load',program:$('computer').value});await command({command:'step',seconds:2});notice('Original program loaded. Spacecraft inputs are not connected.');});
$('step').onclick=()=>action(()=>command({command:'step',seconds:1}));
$('run').onclick=async()=>{if(running){setRunning(false);return;}if(busy||!state.loaded)return;setRunning(true);while(running){if(!busy){busy=true;const start=performance.now();try{await command({command:'step',seconds:.1});}catch(e){setRunning(false);notice(e.message,true);}finally{busy=false;}await delay(Math.max(0,100-(performance.now()-start)));}else await delay(20);}};
for(const key of ['VERB','NOUN','+','-','CLR','7','8','9','PRO','RSET','4','5','6','KEY REL','ENTER','1','2','3','0']){const button=document.createElement('button');button.textContent=key;button.onclick=()=>action(()=>command({command:'key',key}));$('keyboard').appendChild(button);}
$('lamp-test').onclick=()=>action(async()=>{notice('Sending RSET, VERB 35, ENTER to the original AGC…');for(const key of ['RSET','VERB','3','5','ENTER'])await command({command:'key',key});await command({command:'step',seconds:1});notice('V35 completed. The displayed digits come from the flight program’s output channels.');});
$('deda-read').onclick=()=>action(async()=>{await command({command:'deda',address:$('deda-address').value});notice('Readout requested through FP8. The display shows its latest output.');});
$('deda-enter').onclick=()=>action(async()=>{await command({command:'deda',address:$('deda-address').value,value:$('deda-value').value});notice('Data sent through FP8. Use Read out to verify the stored value.');});
function octal(id){const value=$(id).value;if(!/^[0-7]+$/.test(value))throw Error('Enter octal digits 0–7.');return parseInt(value,8);}
$('read-memory').onclick=()=>action(async()=>{const bank=Number($('bank').value);if(!Number.isInteger(bank))throw Error('Bank must be a whole number');const s=await request({command:'memory',bank,address:octal('address')});$('memory-result').textContent='Word: '+s.octal+' (octal)';});
$('write-input').onclick=()=>action(async()=>{await command({command:'input',channel:octal('input-channel'),value:octal('input-value')});notice('Input word applied. Advance the computer to process it.');});
document.addEventListener('visibilitychange',()=>{if(document.hidden)setRunning(false);});
fetch('/api/original/state').then(r=>r.json()).then(s=>{if(s.error)throw Error(s.error);if(s.loaded){$('computer').value=s.program_name;notice('Original program loaded. Spacecraft inputs are not connected.');}render(s);}).catch(e=>notice(e.message,true));

function telemetryValue(row){return row.values.length?row.values.map(v=>v.value.toLocaleString(undefined,{maximumFractionDigits:5})+(row.values.length>1?' (B'+v.scale+')':'')).join(' / ')+' '+row.units:row.raw+' octal';}
function renderTelemetry(rows){
 const focus=new Set(['D.VTAS','D.VTB','D.VVS','D.VGCX','D.VGCY','D.VGCZ','D.VXS','D.VYS','D.VZS']);
 for(const [id,selected] of [['lvdc-navigation',rows.filter(r=>focus.has(r.name))],['lvdc-telemetry',rows]]){
  const box=$(id);box.replaceChildren();
  if(!selected.length){box.textContent='Waiting for the flight program to transmit telemetry.';continue;}
  for(const row of selected){const item=document.createElement('div');item.className='telemetry-item';
   const label=document.createElement('small');label.textContent=row.description||row.name;
   const value=document.createElement('strong');value.textContent=telemetryValue(row);
   const source=document.createElement('small');source.textContent=row.name+' / mode-PIO '+row.channel+' / '+row.seconds.toFixed(3)+' s / '+row.samples+' writes';
   item.append(label,value,source);box.appendChild(item);
  }
 }
}
$('export-telemetry').onclick=()=>{if(!(state.telemetry||[]).length){notice('Advance the LVDC until it transmits telemetry.');return;}const link=document.createElement('a');link.href='/api/original/telemetry.csv';link.download='AS512-latest-telemetry.csv';link.click();};

$('save-checkpoint').onclick=()=>action(async()=>{notice('Saving a reproducible checkpoint…');const s=await command({command:'save_checkpoint'});notice(s.checkpoint);});
$('restore-checkpoint').onclick=()=>action(async()=>{notice('Replaying the saved run and checking its state…');const s=await command({command:'restore_checkpoint'});$('computer').value=s.program_name;notice(s.checkpoint);});
$('send-pulses').onclick=()=>action(async()=>{const counts=Number($('sensor-count').value);if(!Number.isInteger(counts)||counts<-1000||counts>1000)throw Error('Enter a whole number from -1000 to 1000.');await command({command:'sensor',sensor:$('sensor-kind').value,axis:$('sensor-axis').value,counts});notice('Sensor pulses delivered. CDU changes appear as you advance computer time.');});

$('ags-send-signal').onclick=()=>action(async()=>{await command({command:'ags_signal',signal:$('ags-signal').value,value:Number($('ags-signal-value').value)});notice('AGS hardware input applied. Advance to let FP8 process it.');});
