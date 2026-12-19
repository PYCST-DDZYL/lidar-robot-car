// WiFi remote. On boot the car joins the home WiFi from include/secrets.h
// (copy secrets.example.h) and is reachable at http://lidarcar.local or the
// IP printed on serial; LED blue. If that fails within 10 s (or there is no
// secrets.h) it makes its own hotspot "LidarCar" (password 12345678) at
// http://192.168.4.1; LED green, and keeps retrying home WiFi every 30 s.
// Hold a button to drive.
// Car stops if no command arrives for 400 ms (release / lost WiFi = stop).
// Front = curved end, so car "forward" = both motors reversed vs motor-test.
#include <Arduino.h>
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
int speed = 150;                                 // 0-255
unsigned long lastCmd = 0;
WebServer server(80);

void motorA(int s) { analogWrite(IN1, s > 0 ? s : 0); analogWrite(IN2, s < 0 ? -s : 0); }
void motorB(int s) { analogWrite(IN3, s > 0 ? s : 0); analogWrite(IN4, s < 0 ? -s : 0); }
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
<h2>激光雷达小车</h2><p>按住按钮走，松手就停</p>
<div class="g"><div></div><button data-d="f">前</button><div></div>
<button data-d="l">左</button><button class="s" data-d="s">停</button><button data-d="r">右</button>
<div></div><button data-d="b">后</button><div></div></div>
<p id="st">还没按过按钮</p>
<p>速度 <span id="v">150</span></p><input id="sp" type="range" min="80" max="255" value="150">
<script>
let cur=null,t=null;
const N={f:'前',b:'后',l:'左',r:'右',s:'停'};
function send(d){fetch('/cmd?d='+d+'&s='+sp.value).then(r=>{st.textContent=r.ok?'✓ 小车收到：'+N[d]:'✗ 小车回了错误 '+r.status;st.style.color=r.ok?'#4c8':'#e55';}).catch(()=>{st.textContent='✗ 发不出去，手机连不到小车';st.style.color='#e55';});}
function start(d){cur=d;send(d);clearInterval(t);t=setInterval(()=>send(cur),150);}
function stop(){clearInterval(t);cur=null;send('s');}
document.querySelectorAll('button').forEach(b=>{
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);start(b.dataset.d);});
 ['pointerup','pointercancel','pointerleave'].forEach(ev=>b.addEventListener(ev,stop));});
sp.oninput=()=>v.textContent=sp.value;
</script></body></html>)HTML";

void handleCmd() {
  String d = server.arg("d");
  if (server.hasArg("s")) speed = constrain(server.arg("s").toInt(), 0, 255);
  int s = speed, t = speed * 3 / 4;
  if (d == "f") drive(s, s);
  else if (d == "b") drive(-s, -s);
  else if (d == "l") drive(-t, t);
  else if (d == "r") drive(t, -t);
  else stopAll();
  static String lastD = "";
  if (d != lastD) {  // log each change, not every 150 ms repeat
    Serial.printf("cmd %s speed %d from %s\n", d.c_str(), speed, server.client().remoteIP().toString().c_str());
    lastD = d;
  }
  lastCmd = millis();
  server.send(200, "text/plain", "ok");
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopAll();
  Serial.begin(115200);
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
  server.begin();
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
  server.handleClient();
  wifiHousekeeping();
  if (millis() - lastCmd > 400) stopAll();
  delay(2);
}
