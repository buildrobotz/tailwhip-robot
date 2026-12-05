// The tuning page for stage1_web.ino.
//
//   /              the page
//   /cmd?c=...     any serial command ("kp 1.8", "trim -0.5", "stop", "save", ...), queued for the control loop
//   /state?since=N settings, status and the samples after number N, as JSON
//   /log.csv       the last 20 s of samples, for comparing with sim.py
//
// WiFi: copy wifi_secrets.h.example to wifi_secrets.h and put your network's name and password in it. The robot
// then joins your network (2.4 GHz only) and the page is at http://tailwhip.local, or at the address it prints on
// serial ("ip" prints it again). wifi_secrets.h is in .gitignore: this repo is public. Without that file, or if
// your network does not answer in 15 s, the robot is its own access point: join "tailwhip-stage1", open
// http://192.168.4.1 (no internet on your laptop meanwhile).
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif

const char *AP_SSID = "tailwhip-stage1";
const char *AP_PASS = "balance123";           // 8 characters or more. Change it if others are near.
bool wifiJoined = false;

WebServer server(80);
QueueHandle_t cmdQueue = nullptr;
const size_t CMD_LEN = 48;

// 50 Hz samples. The control loop writes, the server task reads; the writer never waits. A reader that is lapped
// (it cannot be: 20 s of room) would only show a wrong point on the plot.
const uint32_t RING = 1024;
float ringF[RING][7];                         // pitch deg, rate dps, u, v m/s, x m, vbat, policy's u
uint32_t ringMs[RING];
volatile uint32_t ringSeq = 0;                // samples written so far

void webSample(uint32_t now) {
  uint32_t i = ringSeq % RING;
  ringMs[i] = now;
  ringF[i][0] = pitch * RAD_TO_DEG;  ringF[i][1] = pitchRate * RAD_TO_DEG;  ringF[i][2] = uOut;
  ringF[i][3] = vUsed;  ringF[i][4] = xEst;  ringF[i][5] = vbat;  ringF[i][6] = uPol;
  ringSeq = ringSeq + 1;
}
void webCommands() {                          // called from loop(): run what the page sent
  if (!cmdQueue) return;
  char buf[CMD_LEN];
  while (xQueueReceive(cmdQueue, buf, 0) == pdTRUE) { quietCmd = true;  handleLine(String(buf));  quietCmd = false; }
}

extern const char PAGE[] PROGMEM;

void handleCmd() {
  String c = server.arg("c");
  char buf[CMD_LEN];
  if (!c.length() || c.length() >= CMD_LEN) { server.send(400, "text/plain", "bad command");  return; }
  c.toCharArray(buf, CMD_LEN);
  bool ok = xQueueSend(cmdQueue, buf, 0) == pdTRUE;
  server.send(ok ? 200 : 503, "text/plain", ok ? "ok" : "busy");
}
void handleState() {
  uint32_t seq = ringSeq, since = (uint32_t)strtoul(server.arg("since").c_str(), nullptr, 10);
  if (since > seq || seq - since > 150) since = seq > 150 ? seq - 150 : 0;      // first call, or a reboot: 3 s
  String j;  j.reserve(6000);
  char b[200];
  snprintf(b, sizeof b, "{\"seq\":%lu,\"armed\":%d,\"enabled\":%d,\"imu\":%d,\"low\":%d,\"battchk\":%d,\"bench\":%d,\"ctl\":%d,\"pol\":%d,\"pus\":%lu,",
           (unsigned long)seq, armed, enabled, imuOk, lowBatt, battChk, benchUntil != 0, ctlMode, POLICY_LOADED, (unsigned long)pUs);
  j += b;
  snprintf(b, sizeof b, "\"vbat\":%.2f,\"pitch\":%.2f,\"orient\":%d,\"inuse\":%d,\"ir\":%d,\"dz\":%.3f,\"trim\":%.2f,\"wnl\":%.1f,\"dir\":%d,",
           vbat, pitch * RAD_TO_DEG, orientStep, irPresent() ? 1 : 0, irStatus, cfg.deadzone, cfg.trimDeg, cfg.wNoload, cfg.dir);
  j += b;
  j += "\"omsg\":\"";  j += orientMsg;  j += "\",\"g\":[";
  for (int k = 0; k < 2; k++) {
    snprintf(b, sizeof b, "%s[%.4f,%.4f,%.4f,%.4f,%.4f,%.3f]", k ? "," : "", cfg.g[k].kp, cfg.g[k].kd, cfg.g[k].ki,
             cfg.g[k].kv, cfg.g[k].kx, cfg.g[k].tc);
    j += b;
  }
  j += "],\"s\":[";
  for (uint32_t n = since; n < seq; n++) {
    uint32_t i = n % RING;
    snprintf(b, sizeof b, "%s[%lu,%.2f,%.1f,%.3f,%.3f,%.3f,%.3f]", n == since ? "" : ",", (unsigned long)ringMs[i],
             ringF[i][0], ringF[i][1], ringF[i][2], ringF[i][3], ringF[i][4], ringF[i][6]);
    j += b;
  }
  j += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}
void handleLog() {
  uint32_t seq = ringSeq, n0 = seq > RING - 16 ? seq - (RING - 16) : 0;
  const Gains &g = cfg.g[irPresent() ? 1 : 0];
  char b[200];
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=stage1_log.csv");
  server.send(200, "text/csv", "");
  snprintf(b, sizeof b, "# kp %.4f kd %.4f ki %.4f kv %.4f kx %.4f dz %.3f trim %.2f wnl %.1f dir %d | %s\n",
           g.kp, g.kd, g.ki, g.kv, g.kx, cfg.deadzone, cfg.trimDeg, cfg.wNoload, cfg.dir, orientMsg);
  server.sendContent(b);
  server.sendContent("ms,pitch_deg,rate_dps,u,v,x,vbat,u_policy\n");
  String chunk;  chunk.reserve(2200);
  for (uint32_t n = n0; n < seq; n++) {
    uint32_t i = n % RING;
    snprintf(b, sizeof b, "%lu,%.2f,%.1f,%.3f,%.3f,%.3f,%.2f,%.3f\n", (unsigned long)ringMs[i], ringF[i][0], ringF[i][1],
             ringF[i][2], ringF[i][3], ringF[i][4], ringF[i][5], ringF[i][6]);
    chunk += b;
    if (chunk.length() > 2000) { server.sendContent(chunk);  chunk = ""; }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}
void webTask(void *) {
  for (;;) { server.handleClient();  vTaskDelay(pdMS_TO_TICKS(2)); }
}
void webBegin() {
  cmdQueue = xQueueCreate(16, CMD_LEN);
#ifdef WIFI_SSID
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                        // modem sleep adds up to 100 ms to every request: STOP should not wait
  WiFi.setHostname("tailwhip");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("joining \"%s\"", WIFI_SSID);
  for (int i = 0; i < 60 && WiFi.status() != WL_CONNECTED; i++) { delay(250);  Serial.print(".");  digitalWrite(PIN_LED, i & 1); }
  Serial.println();
  wifiJoined = WiFi.status() == WL_CONNECTED;
  if (wifiJoined) MDNS.begin("tailwhip");
  else { Serial.println("could not join it: starting my own network instead");  WiFi.disconnect(true); }
#endif
  if (!wifiJoined) { WiFi.mode(WIFI_AP);  WiFi.softAP(AP_SSID, AP_PASS); }
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/cmd", handleCmd);
  server.on("/state", handleState);
  server.on("/log.csv", handleLog);
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, nullptr, 0);
  webInfo();
}
void webInfo() {
  if (wifiJoined) Serial.printf("On your network: open http://%s  (or http://tailwhip.local)\n", WiFi.localIP().toString().c_str());
  else Serial.printf("Own network \"%s\": join it, then open http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Stage 1 tuning</title>
<style>
:root{--bg:#f6f5f1;--card:#fff;--ink:#1d1d1b;--mute:#6b6a65;--line:#dcdad3;--go:#1f7a4d;--stop:#c62828;--a:#2456a6;--b:#b86a00}
@media(prefers-color-scheme:dark){:root{--bg:#161616;--card:#202020;--ink:#eee;--mute:#9a9a95;--line:#383838;--a:#7fa8ee;--b:#e5a04a}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.4 system-ui,sans-serif}
main{max-width:980px;margin:0 auto;padding:12px;display:grid;gap:12px;grid-template-columns:1fr}
@media(min-width:820px){main{grid-template-columns:1fr 1fr}.wide{grid-column:1/3}}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px}
h2{font-size:13px;margin:0 0 8px;color:var(--mute);font-weight:600;text-transform:uppercase;letter-spacing:.04em}
#top{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
#status{font-size:17px;font-weight:600;flex:1;min-width:220px}
.num{font-variant-numeric:tabular-nums}
button,select{font:inherit;padding:8px 12px;border-radius:8px;border:1px solid var(--line);background:var(--card);color:var(--ink);cursor:pointer}
#stop{background:var(--stop);color:#fff;border:0;font-weight:700;font-size:18px;padding:12px 26px}
#go{background:var(--go);color:#fff;border:0;font-weight:600;padding:12px 18px}
.row{display:grid;grid-template-columns:44px 1fr 86px;gap:8px;align-items:center;margin:6px 0}
.row label{font-weight:600}.row input[type=range]{width:100%}
.row input[type=number]{width:100%;font:inherit;padding:5px;border:1px solid var(--line);border-radius:6px;background:var(--card);color:var(--ink)}
.hint{color:var(--mute);font-size:13px;margin:0 0 2px 52px}
.btns{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
canvas{width:100%;height:170px;display:block}
.stat{display:flex;gap:18px;flex-wrap:wrap}.stat div{min-width:80px}.stat b{display:block;font-size:20px}
.stat span{color:var(--mute);font-size:12px}
.lg{font-size:12px;color:var(--mute)}.lg i{display:inline-block;width:10px;height:3px;vertical-align:middle;margin:0 4px 0 10px}
#oflex{display:flex;gap:16px;align-items:center;flex-wrap:wrap}#oflex>div{flex:1;min-width:240px}#otext{margin:0}
#dflex{display:flex;gap:12px;align-items:center;flex-wrap:wrap}.dbtn{font-size:17px;font-weight:600;padding:16px 26px;touch-action:none;user-select:none;-webkit-user-select:none}
.dbtn.on{background:var(--a);color:#fff;border-color:var(--a)}
details{margin-top:6px}summary{cursor:pointer;color:var(--mute)}
ul{margin:6px 0 0;padding-left:18px}
</style></head><body><main>
<div class="card wide" id="top">
  <div id="status">connecting...</div>
  <button id="go">Enable balance</button>
  <label id="ctlbox">Controller <select id="ctl"><option value="pid">PID</option><option value="rl">RL policy</option></select></label>
  <button id="stop">STOP</button>
</div>
<div class="card wide">
  <div class="stat">
    <div><b class="num" id="pitch">-</b><span>pitch, deg (+ = leaning forward)</span></div>
    <div><b class="num" id="u">-</b><span>motor command, -1..1</span></div>
    <div><b class="num" id="vbat">-</b><span>battery, V</span></div>
    <div><b class="num" id="rms">-</b><span>wobble, deg rms over 5 s</span></div>
  </div>
</div>
<div class="card wide" id="ocard">
  <h2>IMU mounting</h2>
  <div id="oflex">
    <svg id="opic" viewBox="0 0 150 120" width="150" height="120" aria-hidden="true">
      <line x1="5" y1="108" x2="145" y2="108" stroke="var(--line)" stroke-width="2"/>
      <g id="obody" style="transform-origin:60px 86px;transition:transform .4s">
        <rect x="50" y="14" width="20" height="74" rx="4" fill="none" stroke="var(--ink)" stroke-width="2"/>
        <line x1="60" y1="8" x2="60" y2="96" stroke="var(--a)" stroke-width="1" stroke-dasharray="3 3"/>
      </g>
      <circle cx="60" cy="86" r="22" fill="none" stroke="var(--ink)" stroke-width="2"/>
      <path d="M100 86h34m-8-6l8 6-8 6" fill="none" stroke="var(--b)" stroke-width="2"/>
      <text x="100" y="76" font-size="11" fill="var(--b)">front</text>
    </svg>
    <div>
      <p id="otext"></p>
      <div class="btns"><button id="obtn"></button><button id="ocancel">Cancel</button></div>
    </div>
  </div>
</div>
<div class="card wide">
  <h2>Drive</h2>
  <div id="dflex">
    <button class="dbtn" id="dback">&larr; Back</button>
    <button class="dbtn" id="dfwd">Forward &rarr;</button>
    <label>speed <input type="range" id="dspd" min="0.03" max="0.30" step="0.01" value="0.08"> <span class="num" id="dval">0.08</span> m/s</label>
  </div>
  <p class="hint" style="margin:8px 0 0">Hold a button, or the left / right arrow key, while it is balancing. Let go and it stops. Start slow.</p>
</div>
<div class="card wide">
  <h2>Last 10 seconds</h2>
  <canvas id="c1"></canvas>
  <div class="lg"><i style="background:var(--a)"></i>pitch, &plusmn;10 deg <i style="background:var(--b)"></i>motor command, &plusmn;1 <span id="pollg"><i style="background:var(--go)"></i>what the policy would command (dashed when it is not driving); one policy step takes <span class="num" id="pus">-</span> ms of the 2.5 ms tick</span></div>
</div>
<div class="card">
  <h2>Gains <select id="set"><option value="0">no wheel sensor (imu)</option><option value="1">with wheel sensor (ir)</option></select></h2>
  <div id="gains"></div>
  <div class="btns"><button data-c="save">Save to flash</button><button id="dflt">Simulator defaults</button></div>
</div>
<div class="card">
  <h2>Balance point and motor</h2>
  <div id="other"></div>
  <div class="btns">
    <button data-c="motor 0.3 1000">Motor test: forward 1 s</button>
    <button data-c="motor -0.3 1000">back 1 s</button>
    <button id="dir">Flip motor direction</button>
    <button data-c="cal">Recalibrate gyro</button>
    <a href="/log.csv"><button>Download last 20 s (CSV)</button></a>
  </div>
  <details><summary>Setup</summary>
    <div class="btns">
    <label><input type="checkbox" id="battchk"> low-battery cut-off (needs the divider on GPIO 36)</label></div>
  </details>
  <details><summary>What to change</summary><ul>
    <li>Upright must read about 0 and tilting forward must read positive. If not, run "Find the mounting" again.</li>
    <li>Motor test forward must roll it forward. If not, flip the direction.</li>
    <li>Creeps one way: trim, half a degree at a time, towards the way it creeps.</li>
    <li>Falls over slowly, motor too weak: raise kp.</li>
    <li>Fast shake or buzz: lower kd. Slow growing swing: raise kd.</li>
    <li>Runs away faster and faster: raise kv.</li>
    <li>Motor hums but the wheel does not move near upright: raise dz. Chatters at rest: lower dz.</li>
  </ul></details>
</div>
</main>
<script>
const $=id=>document.getElementById(id);
const G=[['kp','per rad of lean',0,6,.01],['kd','per rad/s of lean rate',0,1.5,.005],['ki','per rad s',0,5,.01],
         ['kv','per m/s of wheel speed',0,8,.01],['kx','per m of travel',0,2,.005]];
const O=[['trim','balance point, deg',-10,10,.1],['dz','dead-zone step, 0..1',0,.4,.005],['wnl','no-load wheel speed at 6 V, rad/s',5,60,.5]];
let st=null,seq=0,buf=[],busy={},setSel=0;
function cmd(c){return fetch('/cmd?c='+encodeURIComponent(c)).catch(()=>{})}
function rows(el,list,send){
  for(const [k,hint,lo,hi,step] of list){
    const d=document.createElement('div');
    d.innerHTML=`<div class="row"><label>${k}</label><input type="range" id="r_${k}" min="${lo}" max="${hi}" step="${step}">
      <input type="number" id="n_${k}" step="${step}"></div><p class="hint">${hint}</p>`;
    el.appendChild(d);
    const r=d.querySelector('input[type=range]'),n=d.querySelector('input[type=number]');let t=0;
    const push=v=>{busy[k]=Date.now();clearTimeout(t);t=setTimeout(()=>send(k,v),60)};
    r.oninput=()=>{n.value=r.value;push(r.value)};
    n.onchange=()=>{r.value=n.value;push(n.value)};
  }
}
rows($('gains'),G,(k,v)=>cmd('edit '+(setSel?'ir':'imu')).then(()=>cmd(k+' '+v)));
rows($('other'),O,(k,v)=>cmd(k+' '+v));
function put(k,v){ if(Date.now()-(busy[k]||0)<1500||document.activeElement===$('n_'+k))return; $('r_'+k).value=v; $('n_'+k).value=+(+v).toFixed(4) }
$('set').onchange=e=>{setSel=+e.target.value;busy={}};
$('stop').onclick=()=>{drive(0);cmd('stop')};
$('ctl').onchange=e=>cmd('ctl '+e.target.value);
$('go').onclick=()=>cmd('go');
$('dir').onclick=()=>st&&cmd('dir '+(-st.dir));
$('dflt').onclick=()=>{if(confirm('Put every gain back to the simulator defaults?'))cmd('defaults')};
// Drive: hold to go. The robot drops the speed target 0.5 s after the last "drive", so resend while held.
let dsign=0,dtimer=0;
function drive(sg){
  if(sg===dsign)return;
  dsign=sg;clearInterval(dtimer);
  $('dfwd').classList.toggle('on',sg>0);$('dback').classList.toggle('on',sg<0);
  const send=()=>cmd('drive '+(dsign*+$('dspd').value).toFixed(2));
  send();if(sg)dtimer=setInterval(send,150);
}
for(const [id,sg] of [['dfwd',1],['dback',-1]]){const b=$(id);
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);drive(sg)});
  for(const ev of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(ev,()=>drive(0));
  b.addEventListener('contextmenu',e=>e.preventDefault());}
$('dspd').oninput=e=>$('dval').textContent=(+e.target.value).toFixed(2);
document.addEventListener('keydown',e=>{if(e.target.type==='number')return;
  if(e.code==='ArrowRight'){e.preventDefault();drive(1)}else if(e.code==='ArrowLeft'){e.preventDefault();drive(-1)}});
document.addEventListener('keyup',e=>{if(e.code==='ArrowRight'||e.code==='ArrowLeft')drive(0)});
window.addEventListener('blur',()=>drive(0));
// IMU mounting: two poses. owiz: 0 idle, 1 asking for upright, 2 asking for the tilt. The robot's answer is s.orient.
let owiz=0,owait=0;
$('obtn').onclick=()=>{
  if(owiz===0){owiz=1;cmd('orient cancel')}
  else if(owiz===1){owait=Date.now();cmd('orient up')}
  else if(owiz===2){owait=Date.now();cmd('orient fwd')}
  orient(st);
};
$('ocancel').onclick=()=>{owiz=0;cmd('orient cancel');orient(st)};
function orient(s){
  if(!s)return;
  const waiting=Date.now()-owait<1500;
  if(!waiting){
    if(owiz===1&&s.orient===1)owiz=2;
    else if(owiz===2&&s.orient===2)owiz=0;
  }
  const fail=s.orient===3&&owiz>0&&!waiting;
  let t,b,deg=0;
  if(owiz===0){t=(s.orient===2?'Done. ':'')+s.omsg+'. Check: upright reads about 0, tilted forward reads positive.';b='Find the mounting'}
  else if(owiz===1){t='Step 1 of 2. Decide which side of the robot is its front and keep to it. Hold the robot upright and still, as it will stand when it balances.';b='It is upright'}
  else{t='Step 2 of 2. Tilt the top about 30 degrees towards the front and hold it still.';b='It is tilted forward';deg=30}
  if(waiting)t='Measuring, hold still...';
  if(fail)t=s.omsg+'. '+t;
  $('otext').textContent=t;$('otext').style.color=fail?'var(--stop)':'';
  $('obtn').textContent=b;$('obtn').disabled=waiting;$('ocancel').hidden=owiz===0;
  $('obody').style.transform='rotate('+deg+'deg)';
}
$('battchk').onchange=e=>cmd('battchk '+(e.target.checked?1:0));
document.querySelectorAll('button[data-c]').forEach(b=>b.onclick=()=>cmd(b.dataset.c));
document.addEventListener('keydown',e=>{if(e.code==='Space'&&e.target.type!=='number'){e.preventDefault();cmd('stop')}});
let setInit=false;
function status(s){
  if(!s.imu)return['IMU not found: check SDA 21, SCL 22, 3V3, GND','var(--stop)'];
  if(s.bench)return['Motor test running','var(--b)'];
  if(s.low)return['Low battery: motor off','var(--stop)'];
  if(!s.enabled)return['Motor off. Press Enable balance','var(--mute)'];
  if(!s.armed)return['Waiting: hold it within 5 deg of upright','var(--b)'];
  return['Balancing'+(s.ctl?' on the RL policy':'')+(s.inuse?' (wheel sensor in use)':''),'var(--go)'];
}
function draw(){
  const c=$('c1'),r=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
  if(c.width!==w*r){c.width=w*r;c.height=h*r}
  const x=c.getContext('2d');x.setTransform(r,0,0,r,0,0);x.clearRect(0,0,w,h);
  const cs=getComputedStyle(document.body);
  x.strokeStyle=cs.getPropertyValue('--line');x.lineWidth=1;x.beginPath();
  for(const f of[.1,.5,.9]){x.moveTo(0,h*f);x.lineTo(w,h*f)}x.stroke();
  if(!buf.length)return;
  const t1=buf[buf.length-1][0],t0=t1-10000;
  const line=(i,scale,col,dash)=>{x.strokeStyle=cs.getPropertyValue(col);x.lineWidth=dash?1:1.6;x.setLineDash(dash?[4,3]:[]);x.beginPath();let first=true;
    for(const s of buf){if(s[0]<t0)continue;const px=(s[0]-t0)/10000*w,py=h/2-Math.max(-1.2,Math.min(1.2,s[i]/scale))*h*.4;
      first?x.moveTo(px,py):x.lineTo(px,py);first=false}x.stroke()};
  if(st&&st.pol)line(6,1,'--go',!st.ctl);
  line(3,1,'--b');line(1,10,'--a');
}
async function poll(){
  try{
    const s=await(await fetch('/state?since='+seq,{cache:'no-store'})).json();
    if(s.seq<seq)buf=[];
    seq=s.seq;st=s;
    for(const p of s.s)buf.push(p);
    if(buf.length>600)buf=buf.slice(-600);
    const [txt,col]=status(s);$('status').textContent=txt;$('status').style.color=col;
    $('pitch').textContent=s.pitch.toFixed(1);$('vbat').textContent=s.vbat.toFixed(2);
    const last=buf[buf.length-1];$('u').textContent=last?last[3].toFixed(2):'-';
    const t=buf.slice(-250).map(p=>p[1]),m=t.reduce((a,b)=>a+b,0)/(t.length||1);
    $('rms').textContent=t.length?Math.sqrt(t.reduce((a,b)=>a+(b-m)*(b-m),0)/t.length).toFixed(2):'-';
    if(!setInit){setSel=s.inuse;$('set').value=setSel;setInit=true}
    G.forEach(([k],i)=>put(k,s.g[setSel][i]));
    put('trim',s.trim);put('dz',s.dz);put('wnl',s.wnl);
    orient(s);
    if(document.activeElement!==$('ctl'))$('ctl').value=s.ctl?'rl':'pid';
    $('ctl').options[1].disabled=!s.pol;$('ctl').options[1].textContent=s.pol?'RL policy':'RL policy (none loaded)';
    $('pollg').hidden=!s.pol;$('pus').textContent=(s.pus/1000).toFixed(2);
    $('battchk').checked=!!s.battchk;
    draw();
  }catch(e){$('status').textContent='No connection to the robot';$('status').style.color='var(--stop)'}
  setTimeout(poll,150);
}
poll();
</script></body></html>
)HTML";
