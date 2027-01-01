/*
 * Mobile-friendly single-page Web UI + REST API + OTA upload for Truma-Victron Bridge
 * including the optional iDeal LED BLE fairy lights card and /api/fairy endpoint.
 */
#include "diagnostics.h"
#include "web_ui.h"
#include "truma_lin.h"
#include "app_config.h"
#include "storage_sleep.h"
#include "notifications.h"
#include "net_mgr.h"
#include "shelly_rpc.h"
#include "event_log.h"
#if CONFIG_BRIDGE_ENABLE_IDEALLED
#include "idealled_ble.h"
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"
#include "cJSON.h"
#include "sdkconfig.h"

static const char *TAG = "web_ui";

extern const char _binary_install_sh_start[] asm("_binary_install_sh_start");
extern const char _binary_install_sh_end[]   asm("_binary_install_sh_end");
extern const char _binary_uninstall_sh_start[] asm("_binary_uninstall_sh_start");
extern const char _binary_uninstall_sh_end[]   asm("_binary_uninstall_sh_end");
extern const char _binary_dbus_truma_py_start[] asm("_binary_dbus_truma_py_start");
extern const char _binary_dbus_truma_py_end[]   asm("_binary_dbus_truma_py_end");
extern const char _binary_service_run_sh_start[] asm("_binary_service_run_sh_start");
extern const char _binary_service_run_sh_end[]   asm("_binary_service_run_sh_end");


static const char INDEX_HTML[] =
"<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Truma Combi Bridge</title><style>"
"body{font-family:system-ui,-apple-system,sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:12px;max-width:640px;margin:auto}"
"h1{font-size:1.3rem;margin:4px 0 12px}h2{font-size:1rem;margin:14px 0 8px;color:#93c5fd}"
".grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}.card{background:#1f2937;border-radius:10px;padding:10px}"
".lbl{font-size:.75rem;color:#9ca3af}.val{font-size:1.25rem;font-weight:600;margin-top:2px}"
".row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin:8px 0}"
"button,select,input{background:#374151;color:#fff;border:1px solid #4b5563;border-radius:8px;padding:8px 10px;font-size:.9rem}"
"button{cursor:pointer}button.on{background:#2563eb;border-color:#60a5fa}button.warn{background:#991b1b;border-color:#f87171}"
"input[type=range]{flex:1;padding:0}input[type=color]{padding:2px;height:36px;width:54px}"
".pill{display:inline-block;padding:2px 8px;border-radius:999px;font-size:.75rem;background:#374151}"
".ok{background:#065f46}.bad{background:#7f1d1d}.demo{background:#b45309;color:#fef3c7;font-weight:700}pre{background:#030712;padding:8px;border-radius:8px;font-size:.75rem;max-height:200px;overflow:auto;white-space:pre-wrap}"
".note{border-left:4px solid #60a5fa;padding:6px 8px;margin:6px 0;background:#111827;border-radius:4px;overflow-wrap:anywhere}.note.warning{border-color:#fbbf24}.note.alarm{border-color:#f87171}.note .eventTime{color:#9ca3af;font-size:.8rem}</style></head><body>"
"<h1>Truma Combi Bridge <span id='linPill' class='pill'>LIN ...</span> <span id='demoPill' class='pill demo' style='display:none'>DEMO</span></h1><a href='/diag' style='color:#93c5fd'>Diagnostics</a>"
"<div class='grid'>"
"<div class='card'><div class='lbl'>Room Temp</div><div class='val' id='rTemp'>--</div><div class='lbl' id='rTgt'>Target: --</div></div>"
"<div class='card'><div class='lbl'>Water Temp</div><div class='val' id='wTemp'>--</div><div class='lbl' id='wTgt'>Mode: --</div></div>"
"</div>"
"<h2>Notifications</h2><div class='card'>"
"<div id='notifications'>No active notifications</div>"
"<details style='margin-top:8px'><summary>Recent notification events</summary><div id='notifHistory'></div></details>"
"<div class='row' id='simRow' style='display:none;margin-bottom:0'><label><input type='checkbox' id='simErr' onchange='simulate()'> Simulate error</label>"
"<select id='simChoice' onchange='if(document.getElementById(\"simErr\").checked)simulate()'>"
"<option value='1'>Warning W255</option><option value='2' id='simFault'>Fault E517</option>"
"<option value='3'>Freeze risk</option><option value='4'>Freezing</option><option value='5'>Heater link lost</option><option value='6'>Room not reaching setpoint (10 s)</option>"
"</select></div>"
"</div>"
"<div id='fairySec'>"
"<h2>Fairy Lights <span id='ledPill' class='pill'>BLE ...</span></h2><div class='card'>"
"<div class='lbl' id='ledInfo'>Scanning...</div>"
"<div class='row'><button id='bLedPwr' onclick='toggleLedPwr()'>Power: --</button>"
"<button id='bLedXmas' onclick='toggleLedXmas()'>Christmas Mode</button>"
"<input type='color' id='ledCol' value='#ffc878' onchange='setLedColor()'></div>"
"<div class='row'><span class='lbl'>Brightness:</span>"
"<input type='range' id='ledBr' min='5' max='100' value='80' oninput='onLedBr(this.value)' onchange='setLedColor()'>"
"<span id='ledBrVal'>80%</span></div>"
"</div></div>"
"<h2>Truma</h2><div class='card'>"
"<div class='row'><label class='lbl' for='heatSel'>Heat</label>"
"<select id='heatSel' onchange='setHeat(Number(this.value))'>"
"<option value='0'>Off</option><option value='1'>Eco</option><option value='2'>High</option></select></div>"
"<div class='row'><span class='lbl'>Room Setpoint:</span>"
"<input type='range' id='rSlider' min='5' max='30' value='20' oninput='onSlider(this.value)' onchange='setRoom(this.value)'>"
"<span id='rSVal'>20 C</span></div>"
"<div class='row'><button id='bVent' onclick='if(st&&st.status)ctrl({vent:!st.status.vent})'>Vent: --</button></div>"
"<div class='row'><label class='lbl' for='waterSel'>Water</label>"
"<select id='waterSel' onchange='setWater(Number(this.value))'>"
"<option value='0'>Off</option><option value='40' id='wEco'>Eco 40C</option>"
"<option value='60' id='wHot'>Hot 60C</option><option value='200'>Boost</option></select></div>"
"<div class='row'><span class='lbl'>Power Source:</span>"
"<select id='powerSrc' onchange='ctrl({energy_source:Number(this.value)})'>"
"<option value='0'>Gas</option><option value='1'>Mix 900W</option><option value='2'>Mix 1800W</option>"
"<option value='3'>Elec 900W</option><option value='4'>Elec 1800W</option></select></div>"
"<div class='val' id='heaterStatus'>--</div>"
"</div>"
"<h2>Settings &amp; Clock</h2><div class='card'>"
"<div class='row'><span class='lbl'>GX Mode:</span>"
"<select id='gxMode' onchange='toggleGxHelp()'><option value='shelly'>Shelly (default, no GX install)</option>"
"<option value='dbus'>D-Bus (native GX controls)</option></select></div>"
"<div id='dbusBox' style='display:none;background:#111827;border-radius:8px;padding:8px;margin:6px 0'>"
"<div class='lbl' style='margin-bottom:4px'>Run on the GX over SSH to install native D-Bus controls:</div>"
"<div class='row' style='margin:4px 0'><code id='cmdInst' style='font-size:.75rem;flex:1;word-break:break-all'>wget -qO- http://172.26.26.1/gx/install.sh | sh</code>"
"<button type='button' onclick='copyCmd(&quot;cmdInst&quot;)'>Copy</button></div>"
"<div class='lbl' style='margin-top:6px;margin-bottom:4px'>Uninstall:</div>"
"<div class='row' style='margin:4px 0'><code id='cmdUninst' style='font-size:.75rem;flex:1;word-break:break-all'>wget -qO- http://172.26.26.1/gx/uninstall.sh | sh</code>"
"<button type='button' onclick='copyCmd(&quot;cmdUninst&quot;)'>Copy</button></div>"
"</div>"
"<div class='row'><label><input type='checkbox' id='sleepEn'> Enable storage sleep (deep-sleep after 10 min silent LIN)</label></div>"
"<div class='row'><label><input type='checkbox' id='demoMode'> Demo mode (simulate live Truma without LIN; suppresses sleep)</label></div>"
"<div class='row'><span class='lbl'>Electric Switch Mode:</span>"
"<select id='elecMode'><option value='0'>Mix 1 (900W)</option><option value='1'>Mix 2 (1800W)</option>"
"<option value='2'>EL 1 (900W)</option><option value='3'>EL 2 (1800W)</option></select></div>"
"<div class='row'><span class='lbl'>Temperature Unit:</span><select id='tempUnit'><option value='C'>&deg;C</option><option value='F'>&deg;F</option></select></div>"
"<div class='row'><span class='lbl'>Clock Format:</span><select id='clockFormat'><option value='24'>24-hour</option><option value='12'>12-hour</option></select></div>"
"<div class='row'><span class='lbl'>Timezone (POSIX):</span><input id='tz' style='flex:1' maxlength='63' placeholder='EST5EDT,M3.2.0,M11.1.0'></div>"
"<div style='font-size:.8rem;color:#9ca3af;margin-bottom:8px'>POSIX TZ string; POSIX offsets are inverted. Examples: US Eastern EST5EDT,M3.2.0,M11.1.0 (default), US Central CST6CDT,M3.2.0,M11.1.0, UTC UTC0. Leave blank to reset to the default.</div>"
"<div class='row'><label><input type='checkbox' id='clkSync'> Auto-sync CP Plus clock</label>"
"<button onclick='syncTime()'>Sync Clock from Browser</button></div>"
"<div class='row' id='ledTgtRow'><span class='lbl'>Fairy Lights MAC/Name (blank=auto):</span>"
"<input id='ledTgt' style='flex:1' placeholder='ISP-XXXXXX or AA:BB:...'></div>"
"<div class='row' id='wifiRow'><span class='lbl'>WiFi SSID:</span><input id='ssid' style='width:120px'>"
"<input id='pass' type='password' placeholder='Password' style='width:120px'></div>"
"<h3 style='font-size:.95rem;margin:14px 0 6px'>Notification settings</h3>"
"<div class='row'><span class='lbl'>Heater type:</span><select id='heaterType'><option value='gas'>Combi / Combi E (gas)</option><option value='diesel'>Combi D / Combi D E (diesel)</option></select></div>"
"<div class='row'><span class='lbl'>Freeze risk below:</span><input type='number' step='0.1' id='freezeRisk' style='width:100px'><span class='thresholdUnit'></span></div>"
"<div class='row'><span class='lbl'>Freezing below (room):</span><input type='number' step='0.1' id='freezing' style='width:100px'><span class='thresholdUnit'></span></div>"
"<div class='row'><label class='lbl' for='roomTimeout'>Room not reaching setpoint after:</label><input type='number' min='1' max='1440' step='1' id='roomTimeout' style='width:100px'><span>minutes</span></div>"
"<div class='row'><label class='lbl' for='roomTolerance'>Room setpoint tolerance:</label><input type='number' step='0.1' id='roomTolerance' style='width:100px'><span id='roomToleranceUnit'></span></div>"
"<div id='notifyToggles'></div>"
"<div class='row'><button onclick='saveCfg()'>Save Settings</button><span id='cfgMsg' class='lbl'></span></div>"
"</div>"
"<h2>System &amp; OTA</h2><div class='card'>"
"<div class='lbl' id='sysInfo'>--</div>"
"<div class='row'><input type='file' id='otaFile' accept='.bin'><button onclick='doOta()'>Upload OTA</button>"
"<button class='warn' onclick='doReboot()'>Reboot</button></div>"
"<div id='otaMsg' class='lbl'></div>"
"</div>"
"<h2>Event Log</h2><pre id='logs'>Loading...</pre>"
"<script>"
"let st=null;"
"let unit='C',sliderC=20,unitsReady=false;"
"function toUnit(c){return unit=='F'?c*9/5+32:c;}"
"function showTemp(c,dec){return (dec?toUnit(c).toFixed(1):String(Math.round(toUnit(c))))+' \\u00b0'+unit;}"
"function showSlider(){const el=document.getElementById('rSlider');el.min=unit=='F'?41:5;el.max=unit=='F'?86:30;el.value=String(Math.round(toUnit(sliderC)));onSlider(el.value);}"
"function applyUnit(u){u=u=='F'?'F':'C';if(unitsReady&&u==unit)return;unit=u;unitsReady=true;showSlider();"
"document.getElementById('wEco').textContent='Eco '+Math.round(toUnit(40))+'\\u00b0'+unit;"
"document.getElementById('wHot').textContent='Hot '+Math.round(toUnit(60))+'\\u00b0'+unit;}"
"async function api(u,o){const r=await fetch(u,o);if(!r.ok)throw new Error(await r.text());return r.json();}"
"function toHex(r,g,b){return '#'+[r,g,b].map(x=>x.toString(16).padStart(2,'0')).join('');}"
"async function refresh(){try{"
"st=await api('/api/status');if(st.temp_unit)applyUnit(st.temp_unit);const shownTarget=st.target_room_c>=5?st.target_room_c:(st.last_room_target_c||sliderC);if(shownTarget>=5&&shownTarget!==sliderC){sliderC=shownTarget;if(document.activeElement!==document.getElementById('rSlider'))showSlider();}"
"const p=document.getElementById('linPill');"
"p.textContent=st.demo_mode?'DEMO (Simulated)':(st.lin_alive?(st.cp_plus_registered?'LIN OK':'LIN Init?'):'LIN Offline');"
"document.getElementById('demoPill').style.display=st.demo_mode?'inline-block':'none';"
"p.className='pill '+(st.lin_alive&&st.cp_plus_registered?'ok':'bad');"
"document.getElementById('rTemp').textContent=st.room_temp_valid?showTemp(st.room_temp_c,true):'--';"
"document.getElementById('wTemp').textContent=st.water_temp_valid?showTemp(st.water_temp_c,true):'--';"
"document.getElementById('rTgt').textContent='Target: '+(st.target_room_c>=5?showTemp(st.target_room_c,false):'Off');"
"document.getElementById('wTgt').textContent='Mode: '+({0:'Off',40:'Eco',60:'Hot',200:'Boost'}[st.target_water_c]||st.target_water_c);"
"const hs=document.getElementById('heatSel');if(document.activeElement!==hs)hs.value=String(st.target_room_c>=5?(st.heating_mode==10?2:1):0);"
"const ws=document.getElementById('waterSel');if(document.activeElement!==ws)ws.value=String(st.target_water_c);"
"if(st.fairy){"
"const f=st.fairy;const lp=document.getElementById('ledPill');"
"lp.textContent=f.ready?'BLE Ready':(f.connected?'BLE Settling':'BLE Scanning');"
"lp.className='pill '+(f.ready?'ok':'bad');"
"document.getElementById('ledInfo').textContent=f.connected?(f.name+' ('+f.mac+', '+(f.type1?'TYPE1':'TYPE2')+')'):'Searching for ISP-/IDL-/ULK-...';"
"const bp=document.getElementById('bLedPwr');bp.textContent='Power: '+(f.on?'ON':'OFF');bp.className=f.on?'on':'';"
"const bx=document.getElementById('bLedXmas');bx.className=(f.on&&f.christmas)?'on':'';"
"}else{document.getElementById('fairySec').style.display='none';document.getElementById('ledTgtRow').style.display='none';}"
"const bs=st.status||{};"
"document.getElementById('bVent').textContent='Vent: '+(bs.vent?'ON':'OFF');"
"document.getElementById('bVent').className=bs.vent?'on':'';"
"const src=bs.on_gas&&bs.on_electric?': Gas + Electric':bs.on_gas?': Gas':bs.on_electric?': Electric':'';"
"let heaterText;"
"if((st.demo_mode&&Number(st.demo_simulation)===5)||((!st.lin_alive||!st.has_status)&&!st.demo_mode))heaterText='Link lost';"
"else if(bs.error)heaterText='Error';"
"else if(bs.heating)heaterText='Heating'+src;"
"else if(bs.at_temp)heaterText='At Temp'+src;"
"else if(bs.vent)heaterText='Venting'+src;"
"else if(src)heaterText='Heating'+src;"
"else if(st.target_room_c<5&&st.heating_mode==0&&st.target_water_c==0)heaterText='Off';"
"else heaterText='Idle';"
"document.getElementById('heaterStatus').textContent='Status: '+(st.demo_mode?'DEMO: ':'')+heaterText;"
"const ps=document.getElementById('powerSrc');"
"if(document.activeElement!==ps){ps.value=String(st.energy_mix==3?(st.el_power_w>=1350?2:1):st.energy_mix==2?(st.el_power_w>=1350?4:3):0);}"
"renderNotifications();"
"document.getElementById('sysInfo').textContent=st.transport+' | '+st.ip+' | '+st.shelly_id+' | FW '+st.fw;"
"}catch(e){console.error(e);}}"
"function toggleGxHelp(){document.getElementById('dbusBox').style.display=document.getElementById('gxMode').value==='dbus'?'block':'none';}"
"let thresholds={freezeRisk:5,freezing:0,roomTolerance:1},thresholdUnit='C',simBusy=false;"
"const el=id=>document.getElementById(id);"
"function showThresholds(u){"
"for(const k of ['freezeRisk','freezing']){const v=thresholds[k];el(k).value=String(Math.round((u=='F'?v*9/5+32:v)*10)/10);}"
"el('roomTolerance').value=String(Math.round((u=='F'?thresholds.roomTolerance*9/5:thresholds.roomTolerance)*10)/10);el('roomToleranceUnit').textContent=u=='F'?'\u00b0F':'\u00b0C';"
"thresholdUnit=u;document.querySelectorAll('.thresholdUnit').forEach(x=>x.textContent=u=='F'?'\u00b0F':'\u00b0C');"
"}"
"function readThresholds(){"
"for(const k of ['freezeRisk','freezing']){"
"const raw=el(k).value;if(raw==='')throw new Error('Enter both freeze thresholds');"
"let v=Number(raw);if(!Number.isFinite(v))throw new Error('Invalid freeze threshold');"
"if(thresholdUnit=='F')v=(v-32)*5/9;"
"const shown=Math.round((thresholdUnit=='F'?thresholds[k]*9/5+32:thresholds[k])*10)/10;"
"if(Number(raw)!==shown)thresholds[k]=Math.round(v*100)/100;"
"}"
"const rawTime=el('roomTimeout').value,minutes=Number(rawTime);"
"if(rawTime===''||!Number.isInteger(minutes)||minutes<1||minutes>1440)throw new Error('Enter a room timeout from 1 to 1440 minutes');"
"const rawTol=el('roomTolerance').value;let tol=Number(rawTol);"
"if(rawTol===''||!Number.isFinite(tol))throw new Error('Enter a room setpoint tolerance');"
"const shownTol=Math.round((thresholdUnit=='F'?thresholds.roomTolerance*9/5:thresholds.roomTolerance)*10)/10;"
"if(tol!==shownTol){if(thresholdUnit=='F')tol=tol*5/9;if(tol<0.1||tol>20)throw new Error(thresholdUnit=='F'?'Room tolerance must be between 0.2 and 36 F':'Room tolerance must be between 0.1 and 20 C');thresholds.roomTolerance=Math.round(tol*100)/100;}"
"}"
"function noteTime(n){"
"if(n.time>1700000000)return new Date(n.time*1000).toLocaleTimeString('en-GB',{hour:'2-digit',minute:'2-digit',second:'2-digit',hourCycle:'h23'});"
"return (n.ms/1000).toFixed(0)+'s after start';"
"}"
"const rendered={};"
"function renderList(id,items,history){"
"const data=JSON.stringify(items||[]);if(rendered[id]===data)return;rendered[id]=data;"
"const box=el(id);box.textContent='';"
"if(!items||!items.length){box.textContent=history?'No recent events':'No active notifications';return;}"
"for(const n of items){"
"const d=document.createElement('div');d.className='note '+(['info','warning','alarm'].includes(n.level)?n.level:'info');"
"const title=document.createElement('strong');title.textContent=n.level.toUpperCase()+(history?' - '+n.event:'')+': ';"
"d.appendChild(title);d.appendChild(document.createTextNode(n.text));"
"const t=document.createElement('span');t.className='eventTime';t.textContent=' ('+noteTime(n)+')';d.appendChild(t);box.appendChild(d);"
"}"
"}"
"function renderNotifications(){"
"renderList('notifications',st.notifications,false);renderList('notifHistory',st.notification_history,true);"
"el('simRow').style.display=st.demo_mode?'flex':'none';"
"el('simFault').textContent=st.heater_diesel?'Fault E560':'Fault E517';"
"if(!simBusy){const v=Number(st.demo_simulation||0);el('simErr').checked=v!==0;if(v)el('simChoice').value=String(v);}"
"}"
"async function simulate(){"
"simBusy=true;"
"try{await api('/api/control',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({demo_simulation:el('simErr').checked?Number(el('simChoice').value):0})});"
"await new Promise(r=>setTimeout(r,700));}catch(e){alert(e.message);}"
"simBusy=false;refresh();"
"}"
"function loadNotificationCfg(c){"
"thresholds={freezeRisk:Number(c.freeze_risk_c),freezing:Number(c.freezing_c),roomTolerance:Number(c.room_tolerance_c)};el('roomTimeout').value=String(c.room_timeout_min);"
"showThresholds(c.temp_unit=='F'?'F':'C');"
"el('heaterType').value=c.heater_type||'gas';"
"const box=el('notifyToggles');box.textContent='';"
"for(const o of c.notification_options||[]){"
"const row=document.createElement('div');row.className='row';"
"const label=document.createElement('label');const input=document.createElement('input');input.type='checkbox';input.dataset.notify=o.key;"
"input.checked=!!c.notify_enabled[o.key];label.appendChild(input);label.appendChild(document.createTextNode(' '+o.label+' ('+o.level+')'));"
"row.appendChild(label);box.appendChild(row);"
"}"
"}"
"function notificationCfg(){"
"readThresholds();const enabled={};"
"document.querySelectorAll('[data-notify]').forEach(x=>enabled[x.dataset.notify]=x.checked);"
"return {room_timeout_min:Number(el('roomTimeout').value),room_tolerance_c:thresholds.roomTolerance,freeze_risk_c:thresholds.freezeRisk,freezing_c:thresholds.freezing,heater_type:el('heaterType').value,notify_enabled:enabled,"
"gx_mode:el('gxMode').value,demo_mode:el('demoMode').checked,sleep_enabled:el('sleepEn').checked};"
"}"
"el('tempUnit').addEventListener('change',()=>{try{readThresholds();}catch(e){}showThresholds(el('tempUnit').value);});"
"function copyCmd(id){const t=document.getElementById(id).textContent;if(navigator.clipboard)navigator.clipboard.writeText(t);else prompt('Copy command:',t);}"
"async function loadCfg(){try{const c=await api('/api/config');"
"document.getElementById('gxMode').value=c.gx_mode||'shelly';toggleGxHelp();"
"document.getElementById('sleepEn').checked=c.sleep_enabled!==false;"
"document.getElementById('demoMode').checked=!!c.demo_mode;"
"document.getElementById('elecMode').value=c.electric_target_mode;"
"document.getElementById('tz').value=c.tz_posix;document.getElementById('clockFormat').value=c.clock_format==12?'12':'24';document.getElementById('tempUnit').value=c.temp_unit=='F'?'F':'C';if(c.last_room_target_c>=5)sliderC=c.last_room_target_c;unitsReady=false;applyUnit(c.temp_unit);"
"document.getElementById('clkSync').checked=c.clock_sync_enable;loadNotificationCfg(c);"
"document.getElementById('ledTgt').value=c.idealled_target||'';"
"document.getElementById('ssid').value=c.wifi_ssid||'';"
"if(!c.wifi_enabled)document.getElementById('wifiRow').style.display='none';"
"}catch(e){}}"
"async function loadLogs(){try{const l=await api('/api/logs');"
"document.getElementById('logs').textContent=l.map(x=>(x.ms/1000).toFixed(1)+'s ['+x.t+'] '+x.m).reverse().join('\\n');"
"}catch(e){}}"
"async function ctrl(b){try{await api('/api/control',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});refresh();}catch(e){alert(e.message);}}"
"async function fairy(b){try{await api('/api/fairy',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});refresh();}catch(e){alert(e.message);}}"
"function setHeat(v){if(!st)return;if(v===0){ctrl({heat:false});return;}if(v===1||v===2){const t=st.target_room_c>=5?st.target_room_c:(st.last_room_target_c||sliderC);ctrl({heat:true,target_room_c:t,fan_high:v===2});}}"
"function onSlider(v){document.getElementById('rSVal').textContent=v+' \\u00b0'+unit;}"
"function setRoom(v){let c=Number(v);if(unit=='F')c=Math.round((c-32)*5/9);c=Math.max(5,Math.min(30,c));ctrl({heat:true,target_room_c:c});}"
"function setWater(m){ctrl({water_mode:m});}"
"function onLedBr(v){document.getElementById('ledBrVal').textContent=v+'%';}"
"function toggleLedPwr(){if(!st||!st.fairy)return;fairy({on:!st.fairy.on});}"
"function toggleLedXmas(){if(!st||!st.fairy)return;fairy({christmas:!(st.fairy.on&&st.fairy.christmas)});}"
"function setLedColor(){const h=document.getElementById('ledCol').value;"
"const r=parseInt(h.slice(1,3),16),g=parseInt(h.slice(3,5),16),b=parseInt(h.slice(5,7),16);"
"const br=Number(document.getElementById('ledBr').value);fairy({r,g,b,brightness:br});}"
"async function saveCfg(){try{await api('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(Object.assign(notificationCfg(),{"
"electric_target_mode:Number(document.getElementById('elecMode').value),temp_unit:document.getElementById('tempUnit').value,"
"tz_posix:document.getElementById('tz').value.trim(),clock_format:Number(document.getElementById('clockFormat').value),"
"clock_sync_enable:document.getElementById('clkSync').checked,"
"idealled_target:document.getElementById('ledTgt').value,"
"wifi_ssid:document.getElementById('ssid').value,"
"wifi_pass:document.getElementById('pass').value}))});"
"applyUnit(document.getElementById('tempUnit').value);refresh();document.getElementById('cfgMsg').textContent='Saved';}catch(e){document.getElementById('cfgMsg').textContent='Error: '+e.message;}}"
"async function syncTime(){try{const epoch=Math.floor(Date.now()/1000);"
"await api('/api/time',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({epoch})});"
"document.getElementById('cfgMsg').textContent='Clock synced';refresh();}catch(e){alert(e.message);}}"
"async function doOta(){const f=document.getElementById('otaFile').files[0];if(!f)return alert('Pick a .bin file');"
"const m=document.getElementById('otaMsg');m.textContent='Uploading...';"
"try{const r=await fetch('/api/ota',{method:'POST',body:f});if(!r.ok)throw new Error(await r.text());"
"m.textContent='OTA OK, rebooting...';}catch(e){m.textContent='OTA failed: '+e.message;}}"
"async function doReboot(){if(!confirm('Reboot bridge?'))return;try{await fetch('/api/reboot',{method:'POST'});}catch(e){}}"
"loadCfg();refresh();loadLogs();setInterval(refresh,3000);setInterval(loadLogs,5000);"
"</script></body></html>";

static esp_err_t send_json(httpd_req_t *req, cJSON *obj)
{
    char *s = cJSON_PrintUnformatted(obj);
    cJSON_Delete(obj);
    if (!s) return httpd_resp_send_500(req);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, s);
    free(s);
    return err;
}

static cJSON *read_json_body(httpd_req_t *req)
{
    int len = req->content_len;
    if (len <= 0 || len > 1024) return NULL;
    char *buf = malloc((size_t)len + 1);
    if (!buf) return NULL;
    int got = httpd_req_recv(req, buf, (size_t)len);
    if (got <= 0) { free(buf); return NULL; }
    buf[got] = '\0';
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    return root;
}

static esp_err_t handle_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_sendstr(req, INDEX_HTML);
}

static esp_err_t handle_api_status(httpd_req_t *req)
{
    truma_state_t st;
    truma_lin_get_state(&st);
    char ip[24], trans[48];
    net_mgr_get_ip(ip, sizeof(ip));
    net_mgr_get_transport_desc(trans, sizeof(trans));
    const esp_app_desc_t *app = esp_app_get_description();

    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "lin_alive", st.lin_alive);
    cJSON_AddBoolToObject(o, "cp_plus_registered", st.cp_plus_registered);
    cJSON_AddBoolToObject(o, "has_status", st.has_status);
    cJSON_AddBoolToObject(o, "has_clock", st.has_clock);
    cJSON_AddBoolToObject(o, "room_temp_valid", st.room_temp_valid);
    cJSON_AddNumberToObject(o, "room_temp_c", st.current_temp_room_c);
    cJSON_AddBoolToObject(o, "water_temp_valid", st.water_temp_valid);
    cJSON_AddNumberToObject(o, "water_temp_c", st.current_temp_water_c);
    cJSON_AddNumberToObject(o, "target_room_c", st.target_temp_room_c);
    cJSON_AddNumberToObject(o, "target_water_c", st.target_temp_water_c);
    cJSON_AddNumberToObject(o, "heating_mode", st.heating_mode);
    cJSON_AddNumberToObject(o, "energy_mix", st.energy_mix);
    cJSON_AddNumberToObject(o, "el_power_w", st.el_power_level_w);
    cJSON_AddNumberToObject(o, "operating_status", st.operating_status);
    cJSON_AddNumberToObject(o, "error_code", st.error_code);
    cJSON_AddNumberToObject(o, "clock_h", st.clock_hour);
    cJSON_AddNumberToObject(o, "clock_m", st.clock_min);
    cJSON_AddNumberToObject(o, "rx_frames", st.rx_frames);
    cJSON_AddNumberToObject(o, "tx_frames", st.tx_frames);
    {
        app_config_t ucfg;
        app_config_get(&ucfg);
        cJSON_AddStringToObject(o, "temp_unit", ucfg.temp_fahrenheit ? "F" : "C");
        cJSON_AddNumberToObject(o, "last_room_target_c", ucfg.last_room_target_c);
        cJSON_AddStringToObject(o, "gx_mode", app_config_gx_mode_name(ucfg.gx_mode));
        cJSON_AddBoolToObject(o, "demo_mode", ucfg.demo_mode);
        #if CONFIG_BRIDGE_ENABLE_IDEALLED
        cJSON_AddBoolToObject(o, "has_fairy_lights", true);
#else
        cJSON_AddBoolToObject(o, "has_fairy_lights", false);
#endif
        {
            bool s_err = (st.error_code != 0 || st.operating_status == 1);
            bool s_heat = (st.target_temp_room_c >= 5 && st.operating_status >= 4 &&
                           !(st.room_temp_valid && st.current_temp_room_c >= (float)st.target_temp_room_c));
            bool s_at = (st.target_temp_room_c >= 5 && st.room_temp_valid &&
                         st.current_temp_room_c >= (float)st.target_temp_room_c);
            bool s_vent = (st.target_temp_room_c < 5 && st.heating_mode != TRUMA_FAN_OFF);
            bool s_idle = (st.target_temp_room_c < 5 && st.heating_mode == TRUMA_FAN_OFF);
            bool s_gas = (st.operating_status >= 4 &&
                          (st.energy_mix == TRUMA_MIX_GAS || st.energy_mix == TRUMA_MIX_MIX));
            bool s_el = (st.operating_status >= 4 &&
                         (st.energy_mix == TRUMA_MIX_ELECTRICITY || st.energy_mix == TRUMA_MIX_MIX));
            cJSON *sb = cJSON_AddObjectToObject(o, "status");
            cJSON_AddBoolToObject(sb, "error", s_err);
            cJSON_AddBoolToObject(sb, "heating", s_heat);
            cJSON_AddBoolToObject(sb, "at_temp", s_at);
            cJSON_AddBoolToObject(sb, "idle", s_idle);
            cJSON_AddBoolToObject(sb, "vent", s_vent);
            cJSON_AddBoolToObject(sb, "on_gas", s_gas);
            cJSON_AddBoolToObject(sb, "on_electric", s_el);
        }
    }
    cJSON_AddStringToObject(o, "ip", ip);
    cJSON_AddStringToObject(o, "transport", trans);
    cJSON_AddStringToObject(o, "shelly_id", shelly_rpc_device_id());
    cJSON_AddStringToObject(o, "fw", app->version);
    storage_sleep_add_json(o);
    notifications_add_json(o);

#if CONFIG_BRIDGE_ENABLE_IDEALLED
    idealled_state_t led;
    idealled_ble_get_state(&led);
    cJSON *f = cJSON_CreateObject();
    cJSON_AddBoolToObject(f, "connected", led.connected);
    cJSON_AddBoolToObject(f, "ready", led.ready);
    cJSON_AddBoolToObject(f, "type1", led.is_type1);
    cJSON_AddStringToObject(f, "name", led.dev_name);
    cJSON_AddStringToObject(f, "mac", led.dev_mac);
    cJSON_AddBoolToObject(f, "on", led.power_on);
    cJSON_AddNumberToObject(f, "r", led.r);
    cJSON_AddNumberToObject(f, "g", led.g);
    cJSON_AddNumberToObject(f, "b", led.b);
    cJSON_AddNumberToObject(f, "brightness", led.brightness_pct);
    cJSON_AddBoolToObject(f, "christmas", led.christmas_mode);
    cJSON_AddItemToObject(o, "fairy", f);
#endif

    return send_json(req, o);
}


static bool deny_if_not_cerbo(httpd_req_t *req)
{
    if (shelly_rpc_peer_allowed(req)) return false;
    httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Control is limited to the Cerbo subnet");
    return true;
}

static esp_err_t handle_api_control(httpd_req_t *req)
{
    if (deny_if_not_cerbo(req)) return ESP_FAIL;
    cJSON *root = read_json_body(req);
    if (!root) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON");

    truma_state_t st;
    truma_lin_get_state(&st);
    app_config_t cfg;
    app_config_get(&cfg);

    const cJSON *j_heat = cJSON_GetObjectItemCaseSensitive(root, "heat");
    const cJSON *j_tgt  = cJSON_GetObjectItemCaseSensitive(root, "target_room_c");
    const cJSON *j_fan  = cJSON_GetObjectItemCaseSensitive(root, "fan_high");
    if (cJSON_IsBool(j_heat) || cJSON_IsNumber(j_tgt)) {
        uint8_t current = cfg.last_room_target_c;
        uint8_t effective = 0;
        if (truma_lin_effective_room(&effective) && effective >= 5 && effective <= 30)
            current = effective;
        uint8_t tc = cJSON_IsNumber(j_tgt) ? (uint8_t)j_tgt->valueint : current;
        bool on = cJSON_IsBool(j_heat) ? cJSON_IsTrue(j_heat) : (tc >= 5);
        if (!on) tc = current;
        if (tc >= 5 && tc <= 30) app_config_set_last_room_target(tc);
        uint8_t fan = cJSON_IsBool(j_fan)
                    ? (cJSON_IsTrue(j_fan) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO)
                    : ((st.heating_mode == TRUMA_FAN_HIGH) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO);
        truma_lin_set_room_heat(on, tc, fan);
    } else if (cJSON_IsBool(j_fan)) {
        truma_lin_set_fan_mode(cJSON_IsTrue(j_fan) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO);
    }

    const cJSON *j_sim = cJSON_GetObjectItemCaseSensitive(root, "demo_simulation");
    if (j_sim) {
        if (!cJSON_IsNumber(j_sim) || j_sim->valuedouble != (double)j_sim->valueint ||
            j_sim->valueint < DEMO_SIM_NONE || j_sim->valueint > DEMO_SIM_ROOM) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid demo_simulation");
        }
        if (truma_lin_set_demo_simulation(j_sim->valueint) != ESP_OK) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Simulation is only available in Demo mode");
        }
    }

    const cJSON *j_water = cJSON_GetObjectItemCaseSensitive(root, "water_mode");
    if (j_water) {
        int wm = cJSON_IsNumber(j_water) ? j_water->valueint : -1;
        if (!cJSON_IsNumber(j_water) ||
            (wm != TRUMA_WATER_OFF && wm != TRUMA_WATER_ECO &&
             wm != TRUMA_WATER_HOT && wm != TRUMA_WATER_BOOST)) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid water_mode");
        }
        truma_lin_set_water_mode((truma_water_mode_t)wm);
    }

    const cJSON *j_vent = cJSON_GetObjectItemCaseSensitive(root, "vent");
    if (cJSON_IsBool(j_vent)) {
        uint8_t fan = (st.heating_mode == TRUMA_FAN_HIGH) ? TRUMA_FAN_HIGH : TRUMA_FAN_ECO;
        truma_lin_set_vent(cJSON_IsTrue(j_vent), fan);
    }

    const cJSON *j_esrc = cJSON_GetObjectItemCaseSensitive(root, "energy_source");
    if (cJSON_IsNumber(j_esrc)) {
        switch (j_esrc->valueint) {
            case 0: truma_lin_set_energy(TRUMA_MIX_GAS, 0); break;
            case 1: truma_lin_set_energy(TRUMA_MIX_MIX, 900); break;
            case 2: truma_lin_set_energy(TRUMA_MIX_MIX, 1800); break;
            case 3: truma_lin_set_energy(TRUMA_MIX_ELECTRICITY, 900); break;
            case 4: truma_lin_set_energy(TRUMA_MIX_ELECTRICITY, 1800); break;
            default: break;
        }
    }

    const cJSON *j_emix = cJSON_GetObjectItemCaseSensitive(root, "energy_mix");
    if (cJSON_IsNumber(j_emix)) {
        const cJSON *j_elw = cJSON_GetObjectItemCaseSensitive(root, "el_power_w");
        uint16_t elw = cJSON_IsNumber(j_elw) ? (uint16_t)j_elw->valueint : 0;
        truma_lin_set_energy((truma_energy_mix_t)j_emix->valueint, elw);
    }

    const cJSON *j_elec = cJSON_GetObjectItemCaseSensitive(root, "electric");
    if (cJSON_IsBool(j_elec)) {
        if (!cJSON_IsTrue(j_elec)) {
            truma_lin_set_energy(TRUMA_MIX_GAS, 0);
        } else {
            switch (cfg.electric_target_mode) {
                case ELEC_MODE_MIX1: truma_lin_set_energy(TRUMA_MIX_MIX, 900); break;
                case ELEC_MODE_EL1:  truma_lin_set_energy(TRUMA_MIX_ELECTRICITY, 900); break;
                case ELEC_MODE_EL2:  truma_lin_set_energy(TRUMA_MIX_ELECTRICITY, 1800); break;
                default:             truma_lin_set_energy(TRUMA_MIX_MIX, 1800); break;
            }
        }
    }

    cJSON_Delete(root);
    cJSON *ok = cJSON_CreateObject();
    cJSON_AddBoolToObject(ok, "ok", true);
    return send_json(req, ok);
}

#if CONFIG_BRIDGE_ENABLE_IDEALLED
static esp_err_t handle_api_fairy(httpd_req_t *req)
{
    if (deny_if_not_cerbo(req)) return ESP_FAIL;
    cJSON *root = read_json_body(req);
    if (!root) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON");

    const cJSON *j_on   = cJSON_GetObjectItemCaseSensitive(root, "on");
    const cJSON *j_xmas = cJSON_GetObjectItemCaseSensitive(root, "christmas");
    const cJSON *j_r    = cJSON_GetObjectItemCaseSensitive(root, "r");
    const cJSON *j_g    = cJSON_GetObjectItemCaseSensitive(root, "g");
    const cJSON *j_b    = cJSON_GetObjectItemCaseSensitive(root, "b");
    const cJSON *j_br   = cJSON_GetObjectItemCaseSensitive(root, "brightness");

    if (cJSON_IsBool(j_xmas)) {
        idealled_ble_set_christmas_mode(cJSON_IsTrue(j_xmas));
    } else if (cJSON_IsNumber(j_r) && cJSON_IsNumber(j_g) && cJSON_IsNumber(j_b)) {
        idealled_state_t led;
        idealled_ble_get_state(&led);
        uint8_t br = cJSON_IsNumber(j_br) ? (uint8_t)j_br->valueint : led.brightness_pct;
        idealled_ble_set_rgb((uint8_t)j_r->valueint, (uint8_t)j_g->valueint, (uint8_t)j_b->valueint, br);
    } else if (cJSON_IsBool(j_on)) {
        idealled_ble_set_power(cJSON_IsTrue(j_on));
    }

    cJSON_Delete(root);
    cJSON *ok = cJSON_CreateObject();
    cJSON_AddBoolToObject(ok, "ok", true);
    return send_json(req, ok);
}
#endif

static esp_err_t handle_api_config_get(httpd_req_t *req)
{
    app_config_t cfg;
    app_config_get(&cfg);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "last_room_target_c", cfg.last_room_target_c);
    cJSON_AddNumberToObject(o, "electric_target_mode", cfg.electric_target_mode);
    cJSON_AddBoolToObject(o, "clock_sync_enable", cfg.clock_sync_enable);
    cJSON_AddBoolToObject(o, "sleep_enabled", storage_sleep_enabled());
    cJSON_AddStringToObject(o, "gx_mode", app_config_gx_mode_name(cfg.gx_mode));
    cJSON_AddBoolToObject(o, "demo_mode", cfg.demo_mode);
    cJSON_AddStringToObject(o, "temp_unit", cfg.temp_fahrenheit ? "F" : "C");
    cJSON_AddStringToObject(o, "tz_posix", cfg.tz_posix);
    cJSON_AddNumberToObject(o, "clock_format", cfg.clock_12h ? 12 : 24);
    notifications_config_get_json(o);
    cJSON_AddStringToObject(o, "idealled_target", cfg.idealled_target);
    cJSON_AddStringToObject(o, "wifi_ssid", cfg.wifi_ssid);
#if CONFIG_BRIDGE_NET_WIFI
    cJSON_AddBoolToObject(o, "wifi_enabled", true);
#else
    cJSON_AddBoolToObject(o, "wifi_enabled", false);
#endif
    return send_json(req, o);
}

static esp_err_t handle_api_config_post(httpd_req_t *req)
{
    if (deny_if_not_cerbo(req)) return ESP_FAIL;
    cJSON *root = read_json_body(req);
    if (!root) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON");

    const char *notification_error = notifications_config_validate(root);
    if (notification_error) {
        cJSON_Delete(root);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, notification_error);
    }
    app_config_t cfg;
    app_config_get(&cfg);
    notifications_config_apply(root, &cfg);
    bool wifi_changed = false;
    bool led_changed = false;

    const cJSON *j_em = cJSON_GetObjectItemCaseSensitive(root, "electric_target_mode");
    if (cJSON_IsNumber(j_em)) cfg.electric_target_mode = (uint8_t)j_em->valueint;

    bool unit_changed = false;
    const cJSON *j_unit = cJSON_GetObjectItemCaseSensitive(root, "temp_unit");
    if (j_unit) {
        if (!cJSON_IsString(j_unit) ||
            (strcmp(j_unit->valuestring, "C") != 0 && strcmp(j_unit->valuestring, "F") != 0)) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "temp_unit must be C or F");
        }
        bool f = strcmp(j_unit->valuestring, "F") == 0;
        unit_changed = (f != cfg.temp_fahrenheit);
        cfg.temp_fahrenheit = f;
    }

    const cJSON *j_sleep = cJSON_GetObjectItemCaseSensitive(root, "sleep_enabled");
    if (cJSON_IsBool(j_sleep)) storage_sleep_set_enabled(cJSON_IsTrue(j_sleep));

    bool gx_mode_changed = false;
    const cJSON *j_gx = cJSON_GetObjectItemCaseSensitive(root, "gx_mode");
    if (j_gx) {
        if (!cJSON_IsString(j_gx) ||
            (strcmp(j_gx->valuestring, "shelly") != 0 && strcmp(j_gx->valuestring, "dbus") != 0)) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "gx_mode must be shelly or dbus");
        }
        uint8_t nm = strcmp(j_gx->valuestring, "dbus") == 0 ? GX_MODE_DBUS : GX_MODE_SHELLY;
        gx_mode_changed = (nm != cfg.gx_mode);
        cfg.gx_mode = nm;
    }

    const cJSON *j_demo = cJSON_GetObjectItemCaseSensitive(root, "demo_mode");
    if (cJSON_IsBool(j_demo)) {
        cfg.demo_mode = cJSON_IsTrue(j_demo);
        if (!cfg.demo_mode) truma_lin_set_demo_simulation(0);
    }

    const cJSON *j_cs = cJSON_GetObjectItemCaseSensitive(root, "clock_sync_enable");
    if (cJSON_IsBool(j_cs)) cfg.clock_sync_enable = cJSON_IsTrue(j_cs);

    char previous_tz[sizeof(cfg.tz_posix)];
    strlcpy(previous_tz, cfg.tz_posix, sizeof(previous_tz));
    bool clock_changed = false;
    const cJSON *j_cf = cJSON_GetObjectItemCaseSensitive(root, "clock_format");
    if (j_cf) {
        if (!cJSON_IsNumber(j_cf) || (j_cf->valuedouble != 12 && j_cf->valuedouble != 24)) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "clock_format must be 12 or 24");
        }
        bool h12 = j_cf->valuedouble == 12;
        clock_changed = h12 != cfg.clock_12h;
        cfg.clock_12h = h12;
    }

    const cJSON *j_tz = cJSON_GetObjectItemCaseSensitive(root, "tz_posix");
    if (j_tz) {
        if (!cJSON_IsString(j_tz) || strlen(j_tz->valuestring) >= sizeof(cfg.tz_posix)) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "tz_posix must be a string of at most 63 characters");
        }
        const char *tz = j_tz->valuestring;
        bool valid = !tz[0] || strlen(tz) >= 3;
        for (const unsigned char *q = (const unsigned char *)tz; *q; q++) {
            if (*q <= 0x20 || *q >= 0x7f) valid = false;
        }
        if (tz[0] && !((tz[0] >= 'A' && tz[0] <= 'Z') || (tz[0] >= 'a' && tz[0] <= 'z') || tz[0] == '<')) valid = false;
        if (!valid) {
            cJSON_Delete(root);
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid POSIX timezone");
        }
        strlcpy(cfg.tz_posix, tz[0] ? tz : CONFIG_BRIDGE_DEFAULT_TZ, sizeof(cfg.tz_posix));
        if (strcmp(previous_tz, cfg.tz_posix) != 0) clock_changed = true;
    }

    const cJSON *j_lt = cJSON_GetObjectItemCaseSensitive(root, "idealled_target");
    if (cJSON_IsString(j_lt) && strcmp(cfg.idealled_target, j_lt->valuestring) != 0) {
        strlcpy(cfg.idealled_target, j_lt->valuestring, sizeof(cfg.idealled_target));
        led_changed = true;
    }

    const cJSON *j_ssid = cJSON_GetObjectItemCaseSensitive(root, "wifi_ssid");
    if (cJSON_IsString(j_ssid) && strcmp(cfg.wifi_ssid, j_ssid->valuestring) != 0) {
        strlcpy(cfg.wifi_ssid, j_ssid->valuestring, sizeof(cfg.wifi_ssid));
        wifi_changed = true;
    }
    const cJSON *j_pass = cJSON_GetObjectItemCaseSensitive(root, "wifi_pass");
    if (cJSON_IsString(j_pass) && j_pass->valuestring[0]) {
        strlcpy(cfg.wifi_pass, j_pass->valuestring, sizeof(cfg.wifi_pass));
        wifi_changed = true;
    }

    cJSON_Delete(root);
    esp_err_t save_err = app_config_save(&cfg);
    if (save_err != ESP_OK) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not save settings");
    /* Only the clock is updated; clock settings never write heater settings. */
    if (clock_changed) {
        time_t now = time(NULL);
        if (now > 1700000000) {
            struct tm lt;
            localtime_r(&now, &lt);
            truma_lin_set_clock((uint8_t)lt.tm_hour, (uint8_t)lt.tm_min, (uint8_t)lt.tm_sec);
        }
    }
    event_log_add("CFG", "Settings saved (elec=%s, clk_sync=%d)",
                  app_config_elec_mode_name(cfg.electric_target_mode), cfg.clock_sync_enable ? 1 : 0);
    if (wifi_changed) net_mgr_trigger_reconnect();
    /* Update the Cerbo display only; changing units never writes heater settings. */
    if (gx_mode_changed) shelly_rpc_set_enabled(cfg.gx_mode == GX_MODE_SHELLY);
    if (unit_changed) shelly_rpc_notify_all();
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    if (led_changed) idealled_ble_reconnect();
#else
    (void)led_changed;
#endif

    cJSON *ok = cJSON_CreateObject();
    cJSON_AddBoolToObject(ok, "ok", true);
    return send_json(req, ok);
}

static esp_err_t handle_api_time_post(httpd_req_t *req)
{
    if (deny_if_not_cerbo(req)) return ESP_FAIL;
    cJSON *root = read_json_body(req);
    if (!root) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON");
    const cJSON *j_ep = cJSON_GetObjectItemCaseSensitive(root, "epoch");
    if (!cJSON_IsNumber(j_ep) || j_ep->valuedouble < 1700000000.0) {
        cJSON_Delete(root);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid epoch");
    }

    struct timeval tv = { .tv_sec = (time_t)j_ep->valuedouble, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    diagnostics_time_synced("Browser");
    cJSON_Delete(root);

    time_t now = time(NULL);
    struct tm lt;
    localtime_r(&now, &lt);
    truma_lin_set_clock((uint8_t)lt.tm_hour, (uint8_t)lt.tm_min, (uint8_t)lt.tm_sec);

    cJSON *ok = cJSON_CreateObject();
    cJSON_AddBoolToObject(ok, "ok", true);
    return send_json(req, ok);
}

static esp_err_t handle_api_logs(httpd_req_t *req)
{
    char *buf = malloc(8192);
    if (!buf) return httpd_resp_send_500(req);
    event_log_dump_json(buf, 8192);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, buf);
    free(buf);
    return err;
}

static void reboot_delayed_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(800));
#if CONFIG_BRIDGE_ENABLE_IDEALLED
    idealled_ble_save(true);
#endif
    esp_restart();
}

static esp_err_t ota_fail(httpd_req_t *req, httpd_err_code_t code, const char *msg)
{
    storage_sleep_ota_active(false);
    return httpd_resp_send_err(req, code, msg);
}

static esp_err_t handle_api_ota(httpd_req_t *req)
{
    if (deny_if_not_cerbo(req)) return ESP_FAIL;
    storage_sleep_ota_active(true);
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition");

    esp_ota_handle_t h = 0;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h);
    if (err != ESP_OK) return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, esp_err_to_name(err));

    char *buf = malloc(4096);
    if (!buf) { esp_ota_abort(h); storage_sleep_ota_active(false); return httpd_resp_send_500(req); }

    int remaining = req->content_len;
    int timeouts = 0;
    while (remaining > 0) {
        int r = httpd_req_recv(req, buf, remaining > 4096 ? 4096 : remaining);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts <= 5) continue;
            free(buf);
            esp_ota_abort(h);
            return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, "RX failed");
        }
        timeouts = 0;
        err = esp_ota_write(h, buf, (size_t)r);
        if (err != ESP_OK) {
            free(buf);
            esp_ota_abort(h);
            return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, esp_err_to_name(err));
        }
        remaining -= r;
    }
    free(buf);

    err = esp_ota_end(h);
    if (err != ESP_OK) return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, esp_err_to_name(err));
    err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) return ota_fail(req, HTTPD_500_INTERNAL_SERVER_ERROR, esp_err_to_name(err));

#if CONFIG_BRIDGE_ENABLE_IDEALLED
    idealled_ble_save(true);
#endif
    event_log_add("OTA", "Firmware updated (%d bytes), rebooting", req->content_len);
    httpd_resp_sendstr(req, "OK");
    xTaskCreate(reboot_delayed_task, "reboot", 4096, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t handle_api_reboot(httpd_req_t *req)
{
    if (deny_if_not_cerbo(req)) return ESP_FAIL;
    httpd_resp_sendstr(req, "Rebooting");
    xTaskCreate(reboot_delayed_task, "reboot", 4096, NULL, 5, NULL);
    return ESP_OK;
}


static esp_err_t send_embedded_txt(httpd_req_t *req, const char *ctype, const char *start, const char *end)
{
    size_t len = (size_t)(end - start);
    if (len > 0 && start[len - 1] == '\0') len--;
    httpd_resp_set_type(req, ctype);
    return httpd_resp_send(req, start, (ssize_t)len);
}

static esp_err_t handle_gx_install(httpd_req_t *req)
{
    return send_embedded_txt(req, "text/x-shellscript", _binary_install_sh_start, _binary_install_sh_end);
}

static esp_err_t handle_gx_uninstall(httpd_req_t *req)
{
    return send_embedded_txt(req, "text/x-shellscript", _binary_uninstall_sh_start, _binary_uninstall_sh_end);
}

static esp_err_t handle_gx_driver(httpd_req_t *req)
{
    return send_embedded_txt(req, "text/x-python", _binary_dbus_truma_py_start, _binary_dbus_truma_py_end);
}

static esp_err_t handle_gx_run(httpd_req_t *req)
{
    return send_embedded_txt(req, "text/x-shellscript", _binary_service_run_sh_start, _binary_service_run_sh_end);
}

esp_err_t web_ui_init(httpd_handle_t server)
{
    static const httpd_uri_t uris[] = {
        { .uri = "/",            .method = HTTP_GET,  .handler = handle_index },
        { .uri = "/api/status",  .method = HTTP_GET,  .handler = handle_api_status },
        { .uri = "/api/control", .method = HTTP_POST, .handler = handle_api_control },
#if CONFIG_BRIDGE_ENABLE_IDEALLED
        { .uri = "/api/fairy",   .method = HTTP_POST, .handler = handle_api_fairy },
#endif
        { .uri = "/api/config",  .method = HTTP_GET,  .handler = handle_api_config_get },
        { .uri = "/api/config",  .method = HTTP_POST, .handler = handle_api_config_post },
        { .uri = "/api/time",    .method = HTTP_POST, .handler = handle_api_time_post },
        { .uri = "/api/logs",    .method = HTTP_GET,  .handler = handle_api_logs },
        { .uri = "/api/ota",     .method = HTTP_POST, .handler = handle_api_ota },
        { .uri = "/api/reboot",  .method = HTTP_POST, .handler = handle_api_reboot },
        { .uri = "/gx/install.sh",    .method = HTTP_GET, .handler = handle_gx_install },
        { .uri = "/gx/uninstall.sh",  .method = HTTP_GET, .handler = handle_gx_uninstall },
        { .uri = "/gx/dbus_truma.py", .method = HTTP_GET, .handler = handle_gx_driver },
        { .uri = "/gx/run",           .method = HTTP_GET, .handler = handle_gx_run },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(server, &uris[i]);
    }
    ESP_LOGI(TAG, "Web UI registered on HTTP server");
    return diagnostics_init(server);
}
