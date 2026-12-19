// WiFi remote. On boot the car joins the home WiFi from include/secrets.h
// (copy secrets.example.h) and is reachable at http://lidarcar.local or the
// IP printed on serial; LED blue. If that fails within 10 s (or there is no
// secrets.h) it makes its own hotspot "LidarCar" (password 12345678) at
// http://192.168.4.1; LED green, and keeps retrying home WiFi every 30 s.
// Hold a button to drive.
// Car stops if no command arrives for 400 ms (release / lost WiFi = stop).
// Front = curved end, so car "forward" = both motors reversed vs motor-test.
// Straight-line trim (-30..+30 %, saved in flash via Preferences): negative
// slows the left wheel, positive slows the right, on forward/backward only.
// A turning motor never gets less than MIN_PWM (below that the TT motors stall).
// LiDAR: D500/LD19 Tx -> GPIO18 (Serial1, 230400). Each full turn is pushed to
// every WebSocket client on port 81 as one binary message (see sendScan), and
// http://<car>/lidar shows live stats, http://<car>/view draws it in the browser.
// PC viewer: pc/lidar_view.py.
#include <Arduino.h>
#include <WebSocketsServer.h>
#include "lidar.h"
#include "view_page.h"
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>

#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#define WIFI_PASS ""
#endif

const int IN1 = 1, IN2 = 2, IN3 = 42, IN4 = 41;  // A = left wheel, B = right wheel
const int MIN_PWM = 120, MAX_PWM = 255;          // motors stall below MIN_PWM
const int TRIM_MAX = 30;                         // straight-line trim range, %
int speed = 150;                                 // MIN_PWM..MAX_PWM
int trim = 0;                                    // <0 slows left, >0 slows right
unsigned long lastCmd = 0;
WebServer server(80);
WebSocketsServer ws(81);
Preferences prefs;
Ld19 lidar;
const int LIDAR_RX = 18;

// Any nonzero command is lifted to at least MIN_PWM; 0 stays 0 (stopped).
int pwm(int s) {
  if (s == 0) return 0;
  int m = constrain(abs(s), MIN_PWM, MAX_PWM);
  return s > 0 ? m : -m;
}
void motorA(int s) { s = pwm(s); analogWrite(IN1, s > 0 ? s : 0); analogWrite(IN2, s < 0 ? -s : 0); }
void motorB(int s) { s = pwm(s); analogWrite(IN3, s > 0 ? s : 0); analogWrite(IN4, s < 0 ? -s : 0); }
void drive(int left, int right) { motorA(-left); motorB(-right); }  // car frame
void stopAll() { drive(0, 0); }

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no,viewport-fit=cover">
<meta charset="utf-8"><title>小车遥控</title>
<meta name="apple-mobile-web-app-capable" content="yes"><meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-title" content="小车遥控"><meta name="theme-color" content="#111">
<style>body{font-family:sans-serif;text-align:center;background:#111;color:#eee;margin:0;user-select:none;-webkit-user-select:none}
.g{display:grid;grid-template-columns:repeat(3,28vw);gap:3vw;justify-content:center;margin-top:8vh}
button{height:28vw;font-size:9vw;border:0;border-radius:4vw;background:#2a6;color:#fff;touch-action:none}
button:active{background:#4c8}.s{background:#a33}input{width:80vw}</style></head><body>
<h2>激光雷达小车</h2><p>按住按钮走，松手就停 · <a href="/view" style="color:#4c8">看雷达图</a></p>
<div class="g"><div></div><button data-d="f">前</button><div></div>
<button data-d="l">左</button><button class="s" data-d="s">停</button><button data-d="r">右</button>
<div></div><button data-d="b">后</button><div></div></div>
<p id="st">还没按过按钮</p>
<p>速度 <span id="v">150</span></p><input id="sp" type="range" min="120" max="255" value="150">
<p>直行校准 <span id="tv">读取中…</span></p><input id="tr" type="range" min="-30" max="30" value="0">
<p><small>车往左偏 → 往右拖（右轮减速）；往右偏 → 往左拖（左轮减速）</small><br>
<button id="t0" style="height:auto;font-size:4vw;padding:2vw 5vw;background:#555">校准归零</button></p>
<script>
let cur=null,t=null;
const N={f:'前',b:'后',l:'左',r:'右',s:'停'};
function send(d){fetch('/cmd?d='+d+'&s='+sp.value).then(r=>{st.textContent=r.ok?'✓ 小车收到：'+N[d]:'✗ 小车回了错误 '+r.status;st.style.color=r.ok?'#4c8':'#e55';}).catch(()=>{st.textContent='✗ 发不出去，手机连不到小车';st.style.color='#e55';});}
function start(d){cur=d;send(d);clearInterval(t);t=setInterval(()=>send(cur),150);}
function stop(){clearInterval(t);cur=null;send('s');}
document.querySelectorAll('button[data-d]').forEach(b=>{
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);start(b.dataset.d);});
 ['pointerup','pointercancel','pointerleave'].forEach(ev=>b.addEventListener(ev,stop));});
sp.oninput=()=>v.textContent=sp.value;
function tl(x){x=+x;return x==0?'0（不调）':x<0?x+'（左轮慢 '+(-x)+'%）':'+'+x+'（右轮慢 '+x+'%）';}
function num(r){return r.ok?r.text().then(x=>isFinite(parseInt(x))?parseInt(x):Promise.reject()):Promise.reject();}
function saveTrim(){fetch('/trim?v='+tr.value).then(num).then(x=>{tr.value=x;tv.textContent=tl(x)+' 已保存';}).catch(()=>{tv.textContent=tl(tr.value)+' ✗ 没存上';});}
tr.oninput=()=>tv.textContent=tl(tr.value);
tr.onchange=saveTrim;
t0.onclick=()=>{tr.value=0;saveTrim();};
fetch('/trim').then(num).then(x=>{tr.value=x;tv.textContent=tl(x);}).catch(()=>{tv.textContent='读不到（刷新试试）';});
</script></body></html>)HTML";

void handleCmd() {
  String d = server.arg("d");
  if (server.hasArg("s")) speed = constrain(server.arg("s").toInt(), MIN_PWM, MAX_PWM);
  int s = speed, t = speed * 3 / 4;                     // pwm() lifts t to MIN_PWM
  int sl = s * (100 - max(0, -trim)) / 100;             // trim on straight moves only
  int sr = s * (100 - max(0, trim)) / 100;
  if (d == "f") drive(sl, sr);
  else if (d == "b") drive(-sl, -sr);
  else if (d == "l") drive(-t, t);
  else if (d == "r") drive(t, -t);
  else stopAll();
  static String lastD = "";
  if (d != lastD) {  // log each change, not every 150 ms repeat
    Serial.printf("cmd %s speed %d trim %d from %s\n", d.c_str(), speed, trim, server.client().remoteIP().toString().c_str());
    lastD = d;
  }
  lastCmd = millis();
  server.send(200, "text/plain", "ok");
}

// GET /trim -> current value; GET /trim?v=N -> clamp, save to flash, echo it.
void handleTrim() {
  if (server.hasArg("v")) {
    int v = constrain(server.arg("v").toInt(), -TRIM_MAX, TRIM_MAX);
    if (v != trim) {
      trim = v;
      prefs.putInt("trim", trim);
      Serial.printf("trim set to %d (saved)\n", trim);
    }
  }
  server.send(200, "text/plain", String(trim));
}

void sendScan() {
  static uint8_t msg[LIDAR_MSG_MAX];
  static uint16_t seq = 0;
  ws.broadcastBIN(msg, packScan(lidar, ++seq, msg));
}

uint32_t lidarBytes = 0;  // raw bytes seen on the LiDAR pin, for /lidar
void pumpLidar() {
  int avail = Serial1.available();
  lidarBytes += avail;
  while (avail-- > 0)
    if (lidar.feed(Serial1.read()) && ws.connectedClients() > 0) sendScan();
}

void handleLidarStatus() {
  static uint32_t lastScans = 0;
  static unsigned long lastT = 0;
  unsigned long now = millis();
  float hz = lastT ? (lidar.scans - lastScans) * 1000.0f / (now - lastT) : 0;
  lastScans = lidar.scans; lastT = now;
  int valid = 0;
  for (int i = 0; i < lidar.scanCount(); i++) valid += lidar.scan()[i].dist > 0;
  char out[256];
  snprintf(out, sizeof out,
           "bytes on GPIO%d %lu\nscans %lu\nturns/s since last check %.1f\nspeed %u deg/s\npoints last turn %d (valid %d)\n"
           "packets %lu\ncrc errors %lu\nwebsocket clients %d (port 81)\n",
           LIDAR_RX, (unsigned long)lidarBytes, (unsigned long)lidar.scans, hz, lidar.speed(), lidar.scanCount(), valid,
           (unsigned long)lidar.packets, (unsigned long)lidar.crcErrors, ws.connectedClients());
  server.send(200, "text/plain; charset=utf-8", out);
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopAll();
  Serial.begin(115200);
  prefs.begin("car", false);
  trim = constrain(prefs.getInt("trim", 0), -TRIM_MAX, TRIM_MAX);
  Serial.printf("trim %d (from flash)\n", trim);
  neopixelWrite(RGB_PIN, 20, 20, 0);  // yellow = connecting

  bool home = false;
  if (strlen(WIFI_SSID) > 0) {
    Serial.printf("Joining home WiFi '%s'...\n", WIFI_SSID);
    WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
      Serial.printf("  disconnected, reason %d\n", info.wifi_sta_disconnected.reason);
    }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("lidarcar");
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long t0 = millis();
    // This router often rejects the first handshake (reason 202/203) and the
    // ESP32 won't retry after an auth failure on its own, so retry in ~3 s rounds.
    unsigned long tTry = t0;
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      delay(100);
      if (WiFi.status() == WL_CONNECT_FAILED || millis() - tTry > 3000) {
        WiFi.disconnect();
        delay(200);
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        tTry = millis();
      }
    }
    home = WiFi.status() == WL_CONNECTED;
    if (!home) {
      Serial.printf("Home WiFi failed (status %d), hotspot now, retrying every 30 s\n", WiFi.status());
    }
  } else {
    Serial.println("No secrets.h, using hotspot");
  }

  if (home) {
    WiFi.setAutoReconnect(true);
    if (MDNS.begin("lidarcar")) MDNS.addService("http", "tcp", 80);
    neopixelWrite(RGB_PIN, 0, 0, 20);  // blue = on home WiFi
    Serial.printf("On home WiFi, open http://lidarcar.local or http://%s\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.disconnect();
    WiFi.mode(strlen(WIFI_SSID) ? WIFI_AP_STA : WIFI_AP);  // AP_STA: keep retrying home WiFi
    WiFi.softAP("LidarCar", "12345678");
    neopixelWrite(RGB_PIN, 0, 20, 0);  // green = hotspot
    Serial.printf("WiFi 'LidarCar' up, open http://%s\n", WiFi.softAPIP().toString().c_str());
  }

  server.on("/", [] {
    Serial.printf("page opened from %s\n", server.client().remoteIP().toString().c_str());
    server.send_P(200, "text/html; charset=utf-8", PAGE);
  });
  server.on("/cmd", handleCmd);
  server.on("/trim", handleTrim);
  server.on("/lidar", handleLidarStatus);
  server.on("/view", [] { server.send_P(200, "text/html; charset=utf-8", VIEW_PAGE); });
  server.begin();
  ws.begin();
  ws.onEvent([](uint8_t num, WStype_t type, uint8_t *, size_t) {
    if (type == WStype_CONNECTED) Serial.printf("ws client %u connected from %s\n", num, ws.remoteIP(num).toString().c_str());
    if (type == WStype_DISCONNECTED) Serial.printf("ws client %u left\n", num);
  });
  Serial1.setRxBufferSize(4096);  // ~170 ms of LiDAR data at 230400 baud
  Serial1.begin(230400, SERIAL_8N1, LIDAR_RX, -1);
}

// Every 10 s: print the home-WiFi IP. If we fell back to the hotspot, retry
// home WiFi every 30 s; once it joins, the hotspot stays up as well.
void wifiHousekeeping() {
  static unsigned long last = 0, lastRetry = 0;
  static bool mdnsUp = false;
  if (millis() - last < 10000) return;
  last = millis();
  wifi_mode_t m = WiFi.getMode();
  if (m == WIFI_STA)
    Serial.printf("IP %s (%s)\n", WiFi.localIP().toString().c_str(), WiFi.isConnected() ? "connected" : "reconnecting");
  if (m != WIFI_AP_STA) return;
  if (WiFi.isConnected()) {
    if (!mdnsUp) {
      mdnsUp = MDNS.begin("lidarcar");
      if (mdnsUp) MDNS.addService("http", "tcp", 80);
      WiFi.setAutoReconnect(true);
      neopixelWrite(RGB_PIN, 0, 0, 20);  // blue
      Serial.printf("Joined home WiFi later, open http://lidarcar.local or http://%s\n", WiFi.localIP().toString().c_str());
    }
  } else if (!mdnsUp && millis() - lastRetry > 30000) {
    lastRetry = millis();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}

void loop() {
  pumpLidar();
  ws.loop();
  server.handleClient();
  wifiHousekeeping();
  if (millis() - lastCmd > 400) stopAll();
  delay(2);
}
