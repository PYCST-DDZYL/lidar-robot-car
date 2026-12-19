// WiFi remote: the ESP32 makes its own hotspot "LidarCar" (password 12345678).
// Join it from a phone, open http://192.168.4.1, hold a button to drive.
// Car stops if no command arrives for 400 ms (release / lost WiFi = stop).
// Front = curved end, so car "forward" = both motors reversed vs motor-test.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

const int IN1 = 1, IN2 = 2, IN3 = 42, IN4 = 41;  // A = left wheel, B = right wheel
int speed = 150;                                 // 0-255
unsigned long lastCmd = 0;
WebServer server(80);

void motorA(int s) { analogWrite(IN1, s > 0 ? s : 0); analogWrite(IN2, s < 0 ? -s : 0); }
void motorB(int s) { analogWrite(IN3, s > 0 ? s : 0); analogWrite(IN4, s < 0 ? -s : 0); }
void drive(int left, int right) { motorA(-left); motorB(-right); }  // car frame
void stopAll() { drive(0, 0); }

const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<style>body{font-family:sans-serif;text-align:center;background:#111;color:#eee;margin:0;user-select:none;-webkit-user-select:none}
.g{display:grid;grid-template-columns:repeat(3,28vw);gap:3vw;justify-content:center;margin-top:8vh}
button{height:28vw;font-size:9vw;border:0;border-radius:4vw;background:#2a6;color:#fff;touch-action:none}
button:active{background:#4c8}.s{background:#a33}input{width:80vw}</style></head><body>
<h2>LiDAR Car</h2>
<div class="g"><div></div><button data-d="f">↑</button><div></div>
<button data-d="l">←</button><button class="s" data-d="s">■</button><button data-d="r">→</button>
<div></div><button data-d="b">↓</button><div></div></div>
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
  WiFi.softAP("LidarCar", "12345678");
  server.on("/", [] { server.send_P(200, "text/html", PAGE); });
  server.on("/cmd", handleCmd);
  server.begin();
  neopixelWrite(RGB_PIN, 0, 20, 0);  // green = ready
  Serial.printf("WiFi 'LidarCar' up, open http://%s\n", WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();
  if (millis() - lastCmd > 400) stopAll();
  delay(2);
}
