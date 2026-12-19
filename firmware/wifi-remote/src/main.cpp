// WiFi remote. On boot the car joins the home WiFi from include/secrets.h
// (copy secrets.example.h) and is reachable at http://lidarcar.local or the
// IP printed on serial; LED blue. If that fails within 10 s (or there is no
// secrets.h) it makes its own hotspot "LidarCar" (password 12345678) at
// http://192.168.4.1; LED green. Hold a button to drive.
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
<p>速度 <span id="v">150</span></p><input id="sp" type="range" min="80" max="255" value="150">
<script>
let cur=null,t=null;
function send(d){fetch('/cmd?d='+d+'&s='+sp.value).catch(()=>{});}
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
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("lidarcar");
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(200);
    home = WiFi.status() == WL_CONNECTED;
    if (!home) Serial.printf("Home WiFi failed (status %d), falling back to hotspot\n", WiFi.status());
  } else {
    Serial.println("No secrets.h, using hotspot");
  }

  if (home) {
    WiFi.setAutoReconnect(true);
    if (MDNS.begin("lidarcar")) MDNS.addService("http", "tcp", 80);
    neopixelWrite(RGB_PIN, 0, 0, 20);  // blue = on home WiFi
    Serial.printf("On home WiFi, open http://lidarcar.local or http://%s\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP("LidarCar", "12345678");
    neopixelWrite(RGB_PIN, 0, 20, 0);  // green = hotspot
    Serial.printf("WiFi 'LidarCar' up, open http://%s\n", WiFi.softAPIP().toString().c_str());
  }

  server.on("/", [] { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/cmd", handleCmd);
  server.begin();
}

void printIpEvery10s() {
  static unsigned long last = 0;
  if (millis() - last < 10000) return;
  last = millis();
  if (WiFi.getMode() == WIFI_STA)
    Serial.printf("IP %s (%s)\n", WiFi.localIP().toString().c_str(), WiFi.isConnected() ? "connected" : "reconnecting");
}

void loop() {
  server.handleClient();
  printIpEvery10s();
  if (millis() - lastCmd > 400) stopAll();
  delay(2);
}
