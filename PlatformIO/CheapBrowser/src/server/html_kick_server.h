// ============================================================================
// html_kick_server.h   ->  place at  src/server/html_kick_server.h
//
// Kick editor web page + HTTP endpoints.
//
//   GET /kick                   the page (3 x 11 sliders)
//   GET /kick/get               current data set as JSON   (?default=1 -> built-in example kick)
//   GET /kick/set?leg=0&dur=800&x=..11 values..&y=..&z=..
//                               validate + store the data set  (nothing moves)
//   GET /kick/run?leg=0         queue the kick on leg 0 or 3   (motor task executes it)
//
// Include it in main.cpp directly above  #include "server/server.h"  and call
// setupKickRoutes() in setupWiFi() before server.begin().
// See new_custom_kick.h for the complete list of edits.
// ============================================================================
#ifndef HTML_KICK_SERVER_H
#define HTML_KICK_SERVER_H

// The page lives in flash (PROGMEM) and is sent without copying it to the heap.
static const char KICK_PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Kick Editor</title>
<style>
*{box-sizing:border-box}
body{background:#2d2d2d;color:#fff;font-family:sans-serif;margin:0;padding:10px 6px 40px;display:flex;justify-content:center}
.wrap{width:100%;max-width:520px}
h1{font-size:20px;letter-spacing:2px;text-align:center;margin:6px 0 2px}
.sub{text-align:center;color:#999;font-size:12px;margin-bottom:12px}
.row{display:flex;gap:8px;margin:10px 0;align-items:center}
.row label{font-size:13px;color:#bbb;white-space:nowrap}
.row b{font-size:13px;min-width:62px;text-align:right}
.row input[type=range]{flex:1}
button{flex:1;min-height:46px;background:#fff;color:#000;border:4px solid #000;font-size:14px;font-weight:bold;cursor:pointer;box-shadow:0 0 0 3px #00a8ff}
button:active{transform:scale(.96);opacity:.9}
button.leg{box-shadow:0 0 0 3px #555;background:#bbb}
button.leg.on{box-shadow:0 0 0 3px #ffbc00;background:#fff}
button.go{box-shadow:0 0 0 3px #ff4d4d}
button.back{box-shadow:0 0 0 3px #555}
.panel{margin:14px 0;padding:8px 6px 6px;border-left:4px solid var(--c);background:#363636}
.panel h2{font-size:14px;margin:0 0 6px;color:var(--c)}
.panel h2 small{color:#999;font-weight:normal}
.cols{display:flex;position:relative;height:170px}
.col{flex:1;position:relative}
.col input{position:absolute;left:50%;top:50%;width:170px;height:28px;margin:-14px 0 0 -85px;transform:rotate(-90deg);touch-action:none;-webkit-appearance:none;appearance:none;background:transparent}
.col input::-webkit-slider-runnable-track{height:6px;background:#555;border-radius:3px}
.col input::-moz-range-track{height:6px;background:#555;border-radius:3px}
.col input::-webkit-slider-thumb{-webkit-appearance:none;box-sizing:border-box;width:22px;height:22px;margin-top:-8px;border-radius:50%;background:var(--c);border:2px solid #000}
.col input::-moz-range-thumb{box-sizing:border-box;width:22px;height:22px;border-radius:50%;background:var(--c);border:2px solid #000}
.plot{position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none}
.ln{fill:none;stroke:var(--c);stroke-width:2;stroke-linejoin:round;opacity:.9}
.zero{stroke:#888;stroke-width:1;stroke-dasharray:4 4}
.vals,.ph{display:flex}
.vals span,.ph span{flex:1;text-align:center;font-size:10px}
.vals span{color:#ddd;margin-top:4px}
.ph span{color:#888;border-top:1px solid #555;margin-top:3px;padding-top:2px}
.cap{font-size:10px;color:#888;text-align:center;margin-top:2px}
#st{min-height:40px;margin:8px 0;padding:8px;background:#222;border-radius:4px;font-size:13px;color:#ccc}
#st.good{color:#2ed573}#st.bad{color:#ff6b6b}
</style></head><body><div class="wrap">
<h1 id="title">Kick Editor</h1>
<div class="sub">11 keyframes per axis &middot; straight lines in between</div>
<div class="row">
  <button class="leg on" id="leg0">Leg 0<br>front left</button>
  <button class="leg" id="leg3">Leg 3<br>front right</button>
</div>
<div class="row"><label for="dur">Duration</label><input id="dur" type="range" min="200" max="3000" step="50" value="800"><b id="durv">800 ms</b></div>
<div id="panels"></div>
<div class="row">
  <button id="send">Send</button>
  <button id="kick" class="go">Send + Kick</button>
  <button id="reset">Default</button>
</div>
<div id="st">loading&hellip;</div>
<div class="row"><button class="back" id="back">Back to Fight View</button></div>
</div>
<script>
(function(){
'use strict';
var N=11, PAD=11, leg=0;
var CH=[
 {k:'x',t:'X \u00b7 forward / back',min:-60,max:155,c:'#ff4d4d',zero:true},
 {k:'y',t:'Y \u00b7 outward / inward',min:-60,max:155,c:'#00a8ff',zero:true},
 {k:'z',t:'Z \u00b7 height above floor',min:0,max:120,c:'#2ed573',zero:false}
];
function $(s){return document.querySelector(s);}
var st=$('#st');
function say(m,ok){st.textContent=m;st.className=(ok===true?'good':(ok===false?'bad':''));}

CH.forEach(function(c){
  var p=document.createElement('section');
  p.className='panel';p.style.setProperty('--c',c.c);
  p.innerHTML='<h2>'+c.t+' <small>['+c.min+' \u2026 '+c.max+' mm]</small></h2>'+
    '<div class="cols"><svg class="plot"></svg></div><div class="vals"></div><div class="ph"></div><div class="cap">phase %</div>';
  $('#panels').appendChild(p);
  c.cols=p.querySelector('.cols');c.svg=p.querySelector('svg');
  c.valBox=p.querySelector('.vals');c.inp=[];c.val=[];
  var ph=p.querySelector('.ph');
  for(var i=0;i<N;i++){
    var col=document.createElement('div');col.className='col';
    var inp=document.createElement('input');
    inp.type='range';inp.min=c.min;inp.max=c.max;inp.step=1;inp.value=(c.min+c.max)/2;
    inp.addEventListener('input',function(){refresh(c);});
    col.appendChild(inp);c.cols.appendChild(col);c.inp.push(inp);
    var v=document.createElement('span');c.valBox.appendChild(v);c.val.push(v);
    var h=document.createElement('span');h.textContent=i*10;ph.appendChild(h);
  }
});

function draw(c){
  var W=c.cols.clientWidth,H=c.cols.clientHeight,pts=[],i;
  function yOf(v){return PAD+(1-(v-c.min)/(c.max-c.min))*(H-2*PAD);}
  for(i=0;i<N;i++){pts.push(((i+.5)*W/N).toFixed(1)+','+yOf(+c.inp[i].value).toFixed(1));}
  var s='';
  if(c.zero){var y0=yOf(0).toFixed(1);s+='<line class="zero" x1="0" x2="'+W+'" y1="'+y0+'" y2="'+y0+'"/>';}
  s+='<polyline class="ln" points="'+pts.join(' ')+'"/>';
  c.svg.setAttribute('viewBox','0 0 '+W+' '+H);
  c.svg.innerHTML=s;
}
function refresh(c){
  for(var i=0;i<N;i++){c.val[i].textContent=c.inp[i].value;}
  draw(c);
}
function setValues(d){
  $('#dur').value=d.dur;$('#durv').textContent=d.dur+' ms';
  CH.forEach(function(c){
    for(var i=0;i<N;i++){c.inp[i].value=d[c.k][i];}
    refresh(c);
  });
}
function query(){
  var p=['leg='+leg,'dur='+$('#dur').value];
  CH.forEach(function(c){p.push(c.k+'='+c.inp.map(function(i){return i.value;}).join(','));});
  return p.join('&');
}
async function api(path){
  var r=await fetch(path,{cache:'no-store'});
  return r.json();
}
async function doSend(run){
  try{
    say('sending\u2026');
    var j=await api('/kick/set?'+query());
    if(!j.ok){say('Refused: '+j.err,false);return;}
    if(!run){say('Saved on the robot',true);return;}
    j=await api('/kick/run?leg='+leg);
    say(j.ok?'Kick started':'Refused: '+j.err,!!j.ok);
  }catch(e){say('No connection to the robot',false);}
}
function setLeg(n){
  leg=n;
  $('#leg0').className='leg'+(n===0?' on':'');
  $('#leg3').className='leg'+(n===3?' on':'');
}
$('#leg0').onclick=function(){setLeg(0);};
$('#leg3').onclick=function(){setLeg(3);};
$('#dur').addEventListener('input',function(){$('#durv').textContent=this.value+' ms';});
$('#send').onclick=function(){doSend(false);};
$('#kick').onclick=function(){doSend(true);};
$('#back').onclick=function(){window.location.href='/fight';};
$('#reset').onclick=async function(){
  try{setValues(await api('/kick/get?default=1'));say('Example kick loaded (not sent yet)');}
  catch(e){say('No connection to the robot',false);}
};
window.addEventListener('resize',function(){CH.forEach(draw);});
CH.forEach(refresh);
(async function(){
  try{
    var d=await api('/kick/get');
    $('#title').textContent='== '+d.name+' ==';
    setValues(d);
    say('Loaded the data set stored on the robot');
  }catch(e){say('No connection to the robot',false);}
})();
})();
</script></body></html>)rawliteral";

//---------------------------------------------
// helpers
//---------------------------------------------

// "1,2.5,-3" -> out[0..n-1]; false unless there are exactly n values
static bool kickParseCsv(const String& s, float* out, int n)
{
  int idx = 0, start = 0;
  const int len = s.length();
  for (int i = 0; i <= len; i++) {
    if (i == len || s.charAt(i) == ',') {
      if (i == start || idx >= n) return false;      // empty value or too many values
      out[idx++] = s.substring(start, i).toFloat();
      start = i + 1;
    }
  }
  return idx == n;
}

static String kickCsvJson(const float* v, int n)
{
  String s = "[";
  for (int i = 0; i < n; i++) {
    if (i) s += ",";
    s += String(v[i], 1);
  }
  s += "]";
  return s;
}

static String kickToJson(const CustomKick& k)
{
  String s = "{\"name\":\"";
  s += str_robot_name;
  s += "\",\"dur\":";
  s += String(k.durationMs);
  s += ",\"x\":";  s += kickCsvJson(k.x, CustomKick::POINTS);
  s += ",\"y\":";  s += kickCsvJson(k.y, CustomKick::POINTS);
  s += ",\"z\":";  s += kickCsvJson(k.z, CustomKick::POINTS);
  s += "}";
  return s;
}

// {"ok":true}  or  {"ok":false,"err":"..."}   (messages never contain quotes)
static void kickReply(bool ok, const char* err)
{
  String s = ok ? "{\"ok\":true}" : "{\"ok\":false,\"err\":\"";
  if (!ok) { s += err; s += "\"}"; }
  server.send(200, "application/json", s);
}

//---------------------------------------------
// handlers
//---------------------------------------------
void handleKickView()
{
  server.send_P(200, "text/html", KICK_PAGE);
}

void handleKickGet()
{
  CustomKick k;                                              // built-in example kick
  if (!(server.hasArg("default") && server.arg("default") == "1")) {
    k = customKickStore.Snapshot();                          // what is stored on the robot
  }
  server.send(200, "application/json", kickToJson(k));
}

void handleKickSet()
{
  if (!server.hasArg("leg") || !server.hasArg("x") || !server.hasArg("y") || !server.hasArg("z")) {
    kickReply(false, "missing parameters");
    return;
  }
  int leg = server.arg("leg").toInt();
  if (leg != 0 && leg != 3) {
    kickReply(false, "leg must be 0 or 3");
    return;
  }

  CustomKick k;
  if (!kickParseCsv(server.arg("x"), k.x, CustomKick::POINTS) ||
      !kickParseCsv(server.arg("y"), k.y, CustomKick::POINTS) ||
      !kickParseCsv(server.arg("z"), k.z, CustomKick::POINTS)) {
    kickReply(false, "x, y and z need exactly 11 values each");
    return;
  }
  if (server.hasArg("dur")) k.durationMs = server.arg("dur").toInt();
  k.Sanitize();                                              // clamp into the allowed ranges

  char msg[96];
  if (!k.Validate(leg, msg, sizeof(msg))) {                  // IK check of the whole curve
    kickReply(false, msg);
    return;
  }
  customKickStore.Store(k);
  kickReply(true, "");
}

void handleKickRun()
{
  if (!server.hasArg("leg")) {
    kickReply(false, "missing parameter leg");
    return;
  }
  int leg = server.arg("leg").toInt();
  if (leg != 0 && leg != 3) {
    kickReply(false, "leg must be 0 or 3");
    return;
  }
  if (customKickBusy) {
    kickReply(false, "robot is still busy with the last kick");
    return;
  }

  customKickBusy = true;                                     // cleared by RunCustomKick()
  MotionCmd c = {cmd_CustomKick, leg};
  if (xQueueSend(cmdQueue, &c, 0) != pdTRUE) {
    customKickBusy = false;
    kickReply(false, "command queue is full");
    return;
  }
  kickReply(true, "");
}

// call this in setupWiFi() before server.begin()
void setupKickRoutes()
{
  server.on("/kick",     handleKickView);
  server.on("/kick/get", handleKickGet);
  server.on("/kick/set", handleKickSet);
  server.on("/kick/run", handleKickRun);
}

#endif
