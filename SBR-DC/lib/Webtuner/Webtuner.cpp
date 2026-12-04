#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "WebTuner.h"

// ======================= WIFI =======================
#define WIFI_SSID "NGUYENSONMPC"      // 2.4 GHz network (a phone hotspot works)
#define WIFI_PASS "NGUYENSONMPC"
#define HOSTNAME  "sbr"                 // -> http://sbr.local
#define AP_SSID   "SBR-Tuner"           // fallback hotspot if the WiFi above fails
#define AP_PASS   "12345678"            // min 8 chars

// ======================= SHARED WITH MAIN SKETCH =======================
extern float Kp, Ki, Kd, Kt, trim, deadband, angleDeadband;
extern float angle, lastU, gErr;
extern volatile int gPwmL, gPwmR;
extern volatile bool armed, enabled;
extern bool saveGains();
extern bool setParam(const char *k, float v);

static WebServer server(80);

// ======================= WEB PAGE =======================
static const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>SBR Tuner</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:10px;max-width:480px}
.r{display:flex;align-items:center;gap:6px;margin:6px 0}
.r label{width:70px}.r input[type=range]{flex:1}.r input[type=number]{width:72px}
button{padding:10px 12px;margin:4px 2px;font-size:15px;border:0;border-radius:6px}
#st,#pw{font-family:monospace;margin:6px 0;font-size:13px}
canvas{background:#1c1c1c;width:100%;border-radius:6px;display:block}
small{color:#999}
</style></head><body>
<h3>SBR Tuner</h3>
<div id=st>connecting...</div>
<canvas id=c width=360 height=120></canvas>
<small>blue: angle (+-15 deg) / orange: PID output u (+-255)</small>
<div id=pw>PWM -</div>
<canvas id=p width=360 height=200></canvas>
<small>motor PWM: orange = left, green = right. Grid at 25% / 50% / 75% / 100% of 255. Dashed = deadband.</small>
<div id=ctl></div>
<div>
<button onclick="cmd('zero')">Zero trim</button>
<button onclick="cmd('save')">Save</button>
<button onclick="cmd('go')" style="background:#2a7">ENABLE</button>
<button onclick="cmd('stop')" style="background:#d33;color:#fff">STOP</button>
</div>
<div id=msg></div>
<script>
const $=id=>document.getElementById(id);
const P=[['kp','Kp',0,80,0.5],['ki','Ki',0,10,0.05],['kd','Kd',0,5,0.05],
['kt','Kt',0,100,1],
['trim','Trim',-10,10,0.05],['db','Deadband',0,200,1],['adb','Angle DB',0,5,0.05]];
let first=true,H=[],U=[],PL=[],PR=[],DB=0;const last={};const N=180;
function send(k,v,force){const n=Date.now();
 if(force||!(last[k]>n-80)){last[k]=n;fetch('/set?k='+k+'&v='+v).catch(()=>{});}}
P.forEach(([k,n,mn,mx,st])=>{
 $('ctl').insertAdjacentHTML('beforeend',
  `<div class=r><label>${n}</label><input id=s_${k} type=range min=${mn} max=${mx} step=${st}><input id=n_${k} type=number step=${st}></div>`);
 const s=$('s_'+k),nn=$('n_'+k);
 s.oninput=()=>{nn.value=s.value;send(k,s.value)};
 s.onchange=()=>send(k,s.value,1);
 nn.onchange=()=>{s.value=nn.value;send(k,nn.value,1)};
});
async function cmd(c){
 try{const r=await(await fetch('/cmd?c='+c)).text();$('msg').textContent=r;}catch(e){$('msg').textContent='failed';}
 if(c=='zero')first=true;
}
function plot(a,s,col,g,w,h){g.strokeStyle=col;g.lineWidth=1.5;g.beginPath();
 a.forEach((v,i)=>{const x=i*w/N,y=h/2-Math.max(-1,Math.min(1,v/s))*h/2;i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();}
function draw(){
 let c=$('c'),g=c.getContext('2d'),w=c.width,h=c.height;
 g.clearRect(0,0,w,h);g.strokeStyle='#666';g.lineWidth=1;g.beginPath();g.moveTo(0,h/2);g.lineTo(w,h/2);g.stroke();
 plot(H,15,'#2a7fff',g,w,h);plot(U,255,'#ff8a00',g,w,h);
 // PWM graph with grid
 c=$('p');g=c.getContext('2d');const W=c.width,Hh=c.height;
 g.clearRect(0,0,W,Hh);g.font='10px sans-serif';g.fillStyle='#888';
 [-255,-191,-128,-64,0,64,128,191,255].forEach(v=>{
  const y=Hh/2-v/255*Hh/2;g.strokeStyle=v==0?'#888':'#333';g.lineWidth=1;
  g.beginPath();g.moveTo(0,y);g.lineTo(W,y);g.stroke();
  g.fillText((v>0?'+':'')+v,2,Math.min(Hh-2,Math.max(10,y-2)));});
 if(DB>0){g.setLineDash([4,4]);g.strokeStyle='#a33';
  [DB,-DB].forEach(v=>{const y=Hh/2-v/255*Hh/2;g.beginPath();g.moveTo(0,y);g.lineTo(W,y);g.stroke();});
  g.setLineDash([]);}
 plot(PL,255,'#ff8a00',g,W,Hh);plot(PR,255,'#3c6',g,W,Hh);
}
function pct(v){return Math.round(Math.abs(v)/255*100)}
async function poll(){
 try{
  const d=await(await fetch('/state')).json();
  if(first){P.forEach(([k])=>{$('s_'+k).value=d[k];$('n_'+k).value=d[k]});first=false;}
  DB=d.db;
  $('st').textContent=(d.en?(d.on?'BALANCING':'waiting for upright'):'STOPPED')+
   '  ang '+d.ang+'  u '+d.u;
  H.push(d.ang);U.push(d.u);PL.push(d.pl);PR.push(d.pr);
  if(H.length>N){H.shift();U.shift();PL.shift();PR.shift();}
  const pk=Math.max(...PL.map(Math.abs),...PR.map(Math.abs));
  $('pw').textContent='PWM  L '+d.pl+' ('+pct(d.pl)+'%)  R '+d.pr+' ('+pct(d.pr)+'%)  peak '+pk+' ('+pct(pk)+'%)';
  draw();
 }catch(e){$('st').textContent='disconnected';}
 setTimeout(poll,100);
}
poll();
</script></body></html>
)rawliteral";

// ======================= HANDLERS =======================
static void handleRoot() { server.send_P(200, "text/html", PAGE); }

static void handleState() {
  char buf[320];
  snprintf(buf, sizeof(buf),
           "{\"on\":%d,\"en\":%d,\"ang\":%.2f,\"u\":%.0f,\"pl\":%d,\"pr\":%d,"
           "\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,\"kt\":%.3f,\"trim\":%.2f,\"db\":%.0f,\"adb\":%.2f}",
           armed ? 1 : 0, enabled ? 1 : 0, gErr, lastU, (int)gPwmL, (int)gPwmR,
           Kp, Ki, Kd, Kt, trim, deadband, angleDeadband);
  server.send(200, "application/json", buf);
}

static void handleSet() {
  String k = server.arg("k");
  float v = server.arg("v").toFloat();
  server.send(200, "text/plain", setParam(k.c_str(), v) ? "ok" : "unknown param");
}

static void handleCmd() {
  String c = server.arg("c");
  const char *res = "ok";
  if (c == "zero") { trim = angle; res = "trim set to current angle"; }
  else if (c == "save") res = saveGains() ? "saved" : "disarm first (press STOP), then Save";
  else if (c == "stop") { enabled = false; res = "stopped"; }
  else if (c == "go") { enabled = true; res = "enabled"; }
  else res = "unknown cmd";
  server.send(200, "text/plain", res);
}

// ======================= WIFI =======================
// Join your WiFi (station mode); fall back to our own hotspot if that fails
static void startWiFi() {
  WiFi.setHostname(HOSTNAME);        // must come before mode/begin
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WiFi: connecting");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.setSleep(false);            // lower latency
    Serial.printf("\nWiFi OK. Open http://%s  (or http://%s.local)\n",
                  WiFi.localIP().toString().c_str(), HOSTNAME);
  } else {
    Serial.println("\nWiFi failed -> starting own hotspot");
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("Join '%s' (pass %s) and open http://%s\n",
                  AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  }
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

// Runs on core 0 so web traffic never delays the balance loop on core 1
static void webTask(void *) {
  uint32_t lastChk = 0;
  for (;;) {
    server.handleClient();
    if (WiFi.getMode() == WIFI_STA && millis() - lastChk > 5000) {
      lastChk = millis();
      if (WiFi.status() != WL_CONNECTED) WiFi.reconnect();
    }
    vTaskDelay(2);
  }
}

// ======================= PUBLIC =======================
void webBegin() {
  startWiFi();
  server.on("/", handleRoot);
  server.on("/state", handleState);
  server.on("/set", handleSet);
  server.on("/cmd", handleCmd);
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
}