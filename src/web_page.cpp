// web_page.cpp - the instructor page, embedded. Works offline on the AP.
#include <Arduino.h>

extern const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ECU Simulator</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#15171a;color:#e6e6e6}
header{padding:10px 14px;background:#22262b;display:flex;gap:12px;align-items:center;flex-wrap:wrap}
h1{font-size:18px;margin:0}h2{font-size:15px;margin:0 0 8px;color:#9fb3c8}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:12px;padding:12px}
section{background:#1e2226;border-radius:8px;padding:12px}
button,select{background:#2f3640;color:#e6e6e6;border:1px solid #444c56;border-radius:6px;padding:6px 10px;font-size:14px}
button.on{background:#2d6a3e}button.warn{background:#7a3b2e}
label{display:block;margin:6px 0 2px;font-size:13px;color:#aab}
input[type=range]{width:100%}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
.cel{width:22px;height:22px;border-radius:50%;background:#333;display:inline-block}
.cel.lit{background:#f5b400;box-shadow:0 0 10px #f5b400}
.mono{font-family:ui-monospace,monospace}
table{border-collapse:collapse;width:100%;font-size:13px}td,th{padding:3px 5px;border-bottom:1px solid #333;text-align:left}
.tag{font-size:11px;padding:1px 5px;border-radius:4px;background:#444}
.tag.m{background:#2d6a3e}.bar{height:8px;background:#333;border-radius:4px}.bar div{height:8px;background:#4a90d9;border-radius:4px}
</style></head><body>
<header><h1>ECU Simulator</h1>
<select id="prof"></select><button onclick="loadProf()">Load vehicle</button>
<span id="chg"></span><span class="cel" id="cel" title="Check engine"></span><span id="mode" class="mono"></span></header>
<main>
<section><h2>Operator</h2>
<div class="row"><button id="bkey" onclick="cmd('key',S.keyOn?0:1)">Key</button>
<button onclick="cmd('start')">Start</button><button onclick="cmd('stall')">Stall</button><button onclick="cmd('regen')">Service regen (diesel)</button></div>
<label>Accelerator <span id="vapp"></span> %</label><input type="range" id="app" min="0" max="100" oninput="cmd('app',hold.checked?1:0,0,this.value)">
<div class="row"><label><input type="checkbox" id="hold"> hold pedal (else springs back after 3 s)</label></div>
<label>Vehicle speed <span id="vvss"></span> km/h</label><input type="range" id="vss" min="0" max="160" oninput="cmd('vss',0,0,this.value)">
<label>Coolant temp <span id="vect"></span> &deg;C</label><input type="range" id="ect" min="-20" max="110" oninput="cmd('ect',0,0,this.value)">
<label>Fuel level <span id="vfuel"></span> %</label><input type="range" id="fuel" min="0" max="100" oninput="cmd('fuel',0,0,this.value)">
<label>Ambient <span id="vamb"></span> &deg;C</label><input type="range" id="amb" min="-20" max="45" oninput="cmd('ambient',0,0,this.value)">
</section>
<section><h2>Live (what the scan tool sees)</h2><table class="mono" id="live"></table></section>
<section><h2>Faults</h2><div id="faults"></div>
<p style="font-size:12px;color:#99a">Green tag = code seen on the real car. Continuous faults: pending after 5 s, confirmed after another 5 s.</p></section>
<section><h2>Codes by module</h2><div id="mods"></div>
<div class="row" style="margin-top:8px"><button class="warn" onclick="cmd('clear',255)">Clear all (Mode 04)</button></div>
<label>Drive cycle (monitors) <span id="vdc"></span></label><div class="bar"><div id="dc"></div></div>
<label>Next permanent-code check</label><div class="bar"><div id="pc"></div></div>
<p style="font-size:12px;color:#99a">Drive cycle runs while: engine running, ECT &ge; 70 &deg;C, speed &gt; 0.</p></section>
<section><h2>Glitch demo</h2>
<div class="row"><button id="g0" onclick="cmd('gmode',0)">Off</button><button id="g1" onclick="cmd('gmode',1)">Random</button><button id="g2" onclick="cmd('gmode',2)">Scripted 30 s</button></div>
<div class="row" style="margin-top:8px"><button onclick="cmd('gstep',-1)">&#9664; frame</button><button id="gp" onclick="cmd('gplay',S.glitch.playing?0:1)">Play</button><button onclick="cmd('gstep',1)">frame &#9654;</button>
<button onclick="cmd('gseek',240)">Go to ECT drop</button><button onclick="cmd('gseek',400)">Go to RPM drop</button></div>
<p class="mono" id="gframe"></p>
<p style="font-size:12px;color:#99a">Glitches change only what the bus reports. They are shorter than the 5-second rule, so they never set a code: the lesson is catching them on a graph.</p></section>
<section><h2>Settings</h2>
<label>Bench drive cycle length (s)</label><input type="number" id="sdc" min="30" max="1800" onchange="cmd('set',0,0,this.value)">
<label><input type="checkbox" id="sqt" onchange="cmd('set',1,0,this.checked?1:0)"> Quick trips (2nd trigger without a restart)</label>
<label><input type="checkbox" id="sko" onchange="cmd('set',2,0,this.checked?1:0)"> Modules silent with key off</label>
<label>Vehicle change: DLC pin 16 off (s)</label><input type="number" id="s16" min="1" max="15" onchange="cmd('set',3,0,this.value)">
<label>Random glitches per minute</label><input type="number" id="sgr" min="0.5" max="30" step="0.5" onchange="cmd('set',4,0,this.value)">
<p class="mono" id="bus" style="font-size:12px"></p></section>
</main>
<script>
let P=[],S=null,busy={};
const $=id=>document.getElementById(id);
function cmd(t,a=0,b=0,f=0){fetch('/api/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`t=${t}&a=${a}&b=${b}&f=${f}`});
 if(['app','vss','ect','fuel','ambient'].includes(t))busy[t]=Date.now();}
function loadProf(){const s=+$('prof').value;if(!P[s].enabled){alert('This slot is empty until its capture is added.');return}
 if(confirm('Change vehicle? The scan tool loses power for a few seconds, like unplugging it.'))cmd('profile',s)}
function setR(id,key,v){if(Date.now()-(busy[key]||0)>1500)$(id).value=v}
function codes(l){return l.length?l.join(' '):'-'}
async function init(){P=await (await fetch('/api/profiles')).json();
 $('prof').innerHTML=P.map(p=>`<option value="${p.slot}">${p.label}${p.enabled?'':' (empty)'}</option>`).join('');poll()}
async function poll(){try{S=await (await fetch('/api/status')).json();draw()}catch(e){$('mode').textContent='offline'}setTimeout(poll,500)}
async function frame(){if(!S||S.glitch.mode!=2)return;try{const f=await (await fetch('/api/frame?i='+S.glitch.idx)).json();
 $('gframe').textContent=`t=${f.t.toFixed(2)}s  RPM ${f.rpm}  ECT ${f.ect}\u00b0C  VSS ${f.vss}  MAF ${f.maf}  O2 ${f.o2}`}catch(e){}}
function draw(){const p=P[S.slot];if(document.activeElement!=$('prof'))$('prof').value=S.slot;
 $('chg').textContent=S.changing?`Changing vehicle... ${Math.ceil(S.changeLeftMs/1000)} s`:'';
 $('cel').className='cel'+(S.cel?' lit':'');
 $('mode').textContent=!S.keyOn?'KEY OFF':S.cranking?'CRANKING':S.running?'KOER':'KOEO';
 $('bkey').className=S.keyOn?'on':'';$('bkey').textContent=S.keyOn?'Key ON':'Key OFF';
 setR('app','app',S.app);setR('vss','vss',S.vss);setR('ect','ect',S.ectKnob);setR('fuel','fuel',S.fuel);setR('amb','ambient',S.ambient);
 $('vapp').textContent=S.app.toFixed(0);$('vvss').textContent=S.vss.toFixed(0);$('vect').textContent=S.ectKnob.toFixed(0);
 $('vfuel').textContent=S.fuel.toFixed(0);$('vamb').textContent=S.ambient.toFixed(0);
 const rows=[['RPM',S.rpm],['ECT \u00b0C',S.ect],['Load %',S.load],['Module V',S.volt]];
 if(S.diesel)rows.push(['Boost kPa',S.boost],['Glow lamp',S.glow?'ON':'off']);
 else rows.push(['MAP kPa',S.map],['MAF g/s',S.maf],['O2 B1S1 V',S.o2],['STFT B1 %',S.stft]);
 $('live').innerHTML=rows.map(r=>`<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('');
 $('faults').innerHTML=p.faults.map((f,i)=>{const st=S.faults[i]||{};const tr=['','pending','confirmed'][st.trig]||'';
  return `<div class="row" style="margin:4px 0"><button class="${st.on?'on':''}" onclick="cmd('fault',${i},${st.on?0:1})">${st.on?'ON':'off'}</button>
  <span>${f.label}</span><span class="tag ${f.measured?'m':''}">${f.measured?'measured':'inferred'}</span><span class="tag">${tr}</span></div>`}).join('');
 $('mods').innerHTML='<table><tr><th>Module</th><th>Pending</th><th>Current</th><th>Permanent</th></tr>'+S.modules.map((m,i)=>
  `<tr><td>${m.name} ${m.id}${m.online?'':' (silent)'}${m.mil?' MIL':''}<br><span class="mono" style="font-size:11px">01: ${m.pid01}${m.ff?' FF '+m.ff:''}</span></td>
  <td>${codes(m.pending)}</td><td>${codes(m.current)}</td><td>${codes(m.permanent)}</td></tr>`).join('')+'</table>';
 $('dc').style.width=(S.dc*100)+'%';$('pc').style.width=(S.perm*100)+'%';$('vdc').textContent=Math.round(S.dc*100)+'%';
 for(let g=0;g<3;g++)$('g'+g).className=S.glitch.mode==g?'on':'';
 $('gp').textContent=S.glitch.playing?'Pause':'Play';
 if(S.glitch.mode==2)frame();else $('gframe').textContent='';
 const st=S.settings;if(document.activeElement!=$('sdc'))$('sdc').value=st.driveCycleSec;$('sqt').checked=st.quickTrips;
 $('sko').checked=st.keyOffSilent;if(document.activeElement!=$('s16'))$('s16').value=st.pin16OffSec;if(document.activeElement!=$('sgr'))$('sgr').value=st.glitchRate;
 const B=S.bus,states=['STOPPED','RUNNING','BUS_OFF','RECOVERING'];
 const last=B.rxAll?`last rx ${B.lastExtd?'ext ':''}${B.lastId.toString(16).toUpperCase().padStart(B.lastExtd?8:3,'0')}${B.lastRtr?' RTR':''} dlc ${B.lastDlc} data ${B.lastData||'-'}`:'last rx none yet';
 const lastTx=B.tx?`last tx ${B.lastTxId.toString(16).toUpperCase().padStart(3,'0')} dlc ${B.lastTxDlc} data ${B.lastTxData||'-'} ${B.lastTxOk?'queued':'FAILED'}`:'last tx none yet';
 $('bus').innerHTML=`CAN rx ${B.rx} (OBD)  rxAll ${B.rxAll}  tx ${B.tx}  errors ${B.errors}${B.busOff?'  BUS OFF':''}<br>`+
  `TWAI ${B.twaiRunning?'running':'NOT RUNNING'}  state ${states[B.twaiState]||'unknown'}  startErr ${B.twaiStartErr}  attempts ${B.twaiAttempts}<br>`+
  `TWAI counters txErr ${B.txErrCnt}  rxErr ${B.rxErrCnt}  busErr ${B.busErrCnt}  rxMissed ${B.rxMissed}  txFailed ${B.txFailed}<br>${last}<br>${lastTx}<br>`+
  (B.last08Dlc?`last Mode 08 request ${B.last08Id.toString(16).toUpperCase().padStart(3,'0')} dlc ${B.last08Dlc} data ${B.last08Data}`:'no Mode 08 request seen yet')}
init();
</script></body></html>)HTML";
