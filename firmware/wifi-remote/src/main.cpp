// WiFi remote. On boot the car joins the home WiFi from include/secrets.h
// (copy secrets.example.h) and is reachable at http://lidarcar.local or the
// IP printed on serial; LED blue. If that fails within 10 s (or there is no
// secrets.h) it makes its own hotspot "LidarCar" (password 12345678) at
// http://192.168.4.1; LED green, and keeps retrying home WiFi every 30 s.
// Hold a button to drive.
// Car stops if no command arrives for 400 ms (release / lost WiFi = stop).
// Front = caster end (user's choice 2026-12-19; was the curved end): car
// "forward" = motor-test "forward", so drive() passes the signs straight through.
// Straight-line trim (-30..+30 %, saved in flash via Preferences): negative
// slows the left wheel, positive slows the right, on forward/backward only.
// A turning motor never gets less than MIN_PWM (below that the TT motors stall).
// LiDAR: D500/LD19 Tx -> GPIO18 (Serial1, 230400), fixed. Each full turn is pushed to
// every WebSocket client on port 81 as one binary message (see sendScan), and
// http://<car>/lidar shows live stats. PC viewer: pc/lidar_view.py.
// Main page (app_page.h): LiDAR view as background + driving (buttons, arrow
// keys) + "keep straight": scanmatch.h turns each LiDAR turn into a heading,
// hold.h steers the wheels back to the heading locked when a straight move
// started. With the MPU6050 (SDA GPIO5, SCL GPIO6) the gyro gives the heading. Only private (LAN) addresses may use the HTTP or WebSocket server.
#include <Arduino.h>
#include <esp_timer.h>
#include <lwip/sockets.h>
#include <WebSocketsServer.h>
#include "lidar.h"
#include "scanmatch.h"
#include "gyro.h"
#include "hold.h"
#include "selftest.h"
#include "app_page.h"
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <HTTPUpdateServer.h>

#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#define WIFI_PASS ""
#endif

const int IN1 = 1, IN2 = 2, IN3 = 42, IN4 = 41;  // A = RIGHT wheel, B = LEFT wheel (front = caster end)
const int MIN_PWM = 120, MAX_PWM = 255;          // motors stall below MIN_PWM
const int TRIM_MAX = 30;                         // straight-line trim range, %
int speed = 200;                                 // MIN_PWM..MAX_PWM; under ~180 it drifts far more
int trim = 0;                                    // <0 slows left, >0 slows right
unsigned long lastCmd = 0;
WebServer server(80);
// Never waits for a slow client. The library's broadcast writes until the data
// is gone, up to 10 s when a phone has gone to sleep, and the wheels, the stop
// button and the timeout all stand still meanwhile (measured 2026-12-22: 1-3 s,
// once 8 s while driving). So: only clients with room for a whole message get
// it, the others miss that one, and who takes nothing for 3 s is dropped.
class NoWaitServer : public WebSocketsServer {
 public:
  using WebSocketsServer::WebSocketsServer;
  uint32_t skipped = 0, dropped = 0;
  void cast(bool text, const uint8_t *data, size_t len) {
    for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; i++) {
      WSclient_t *c = &_clients[i];
      if (c->status != WSC_CONNECTED || !c->tcp) continue;
      if (room(c->tcp->fd())) {
        lastOk[i] = millis();
        if (text) sendTXT(i, data, len); else sendBIN(i, data, len);
      } else {
        skipped++;
        if (millis() - lastOk[i] > 3000) { dropped++; clientDisconnect(c); }
      }
    }
  }
  void fresh(uint8_t i) { if (i < WEBSOCKETS_SERVER_CLIENT_MAX) lastOk[i] = millis(); }

 private:
  uint32_t lastOk[WEBSOCKETS_SERVER_CLIENT_MAX] = {0};
  // lwIP calls a socket writable from 2873 free bytes on; a turn is ~2500.
  static bool room(int fd) {
    if (fd < 0) return false;
    fd_set w; FD_ZERO(&w); FD_SET(fd, &w);
    struct timeval none = {0, 0};
    return select(fd + 1, NULL, &w, NULL, &none) > 0 && FD_ISSET(fd, &w);
  }
};
NoWaitServer ws(81);
void castText(const char *j) { ws.cast(true, (const uint8_t *)j, strlen(j)); }
Preferences prefs;
Ld19 lidar;
const int lidarRx = 18;            // D500 Tx, fixed (no pin search), 230400 baud
const int GYRO_SDA = 5, GYRO_SCL = 6;  // MPU6050 I2C
ScanMatcher sm;
DriveHold hold;
Gyro gyro;  // MPU6050 on GPIO5/6: if present it steers keep-straight (faster, needs no walls)
SelfTest selfTest;
// The PC drives (see hold.h, nav). Only after "nav on"; any button on any page
// ends it, and it stays off until the next "nav on".
bool navOn = false;
float frontDist = 9;               // m, nearest thing straight ahead of the LiDAR
const int FRONT_AT = 270;          // LiDAR angle (clockwise) that points to the car's front
const float FRONT_STOP = 0.30f, FRONT_HALF = 0.13f;  // m: stop this close; half the width looked at
float headingNow() { return gyro.present ? gyro.heading : sm.heading; }
bool headingOk() { return gyro.present || sm.ok; }
unsigned long lastScanMs = 0;  // when the last LiDAR turn arrived

// Only home-network / hotspot clients: 10/8, 172.16/12, 192.168/16, 169.254/16, 127/8.
bool isLocal(IPAddress ip) {
  return ip[0] == 10 || ip[0] == 127 || (ip[0] == 172 && (ip[1] & 0xF0) == 16) ||
         (ip[0] == 192 && ip[1] == 168) || (ip[0] == 169 && ip[1] == 254);
}
bool refuseRemote() {
  if (isLocal(server.client().remoteIP())) return false;
  server.send(403, "text/plain", "LAN only");
  return true;
}

// Any nonzero command is lifted to at least the floor; 0 stays 0 (stopped).
int pwm(int s) {
  if (s == 0) return 0;
  int m = constrain(abs(s), selfTest.running ? 60 : hold.minPwm, MAX_PWM);
  return s > 0 ? m : -m;
}
void motorA(int s) { s = pwm(s); analogWrite(IN1, s > 0 ? s : 0); analogWrite(IN2, s < 0 ? -s : 0); }
void motorB(int s) { s = pwm(s); analogWrite(IN3, s > 0 ? s : 0); analogWrite(IN4, s < 0 ? -s : 0); }
// Car frame, front = caster end. Seen from that front, motor A is the right
// wheel (the user found left/right reversed on 2026-12-19).
void drive(int left, int right) { motorA(right); motorB(left); }
void stopAll() { drive(0, 0); }

// Wheels ramp toward the target instead of jumping: a full-power start pulls
// the battery down so far that the 5V for the ESP32 and LiDAR sags (seen as
// LiDAR dropouts and brownout resets). Stops and reversals are immediate.
int targetL = 0, targetR = 0;
volatile int outL = 0, outR = 0;   // also set by wheelGuard
const int RAMP_STEP = 10;  // PWM per 10 ms: 120 -> 255 in ~140 ms
int rampTo(int out, int target) {
  if (target == 0 || (out > 0) != (target > 0)) return target == 0 ? 0 : (target > 0 ? MIN_PWM : -MIN_PWM);
  int a = abs(out) < MIN_PWM ? MIN_PWM : abs(out), b = abs(target);
  a = a < b ? min(a + RAMP_STEP, b) : b;  // speed up gently, slow down at once
  return target > 0 ? a : -a;
}
void rampWheels() {
  static unsigned long last = 0;
  if (millis() - last < 10) return;
  last = millis();
  int l = rampTo(outL, targetL), r = rampTo(outR, targetR);
  if (l != outL || r != outR) { outL = l; outR = r; drive(outL, outR); }
}
void applyDrive() {
  Wheels w = hold.wheels(speed, trim);
  targetL = w.left; targetR = w.right;
  if (w.left == 0 && w.right == 0) { outL = outR = 0; drive(0, 0); }  // stop at once
}

// Last line of defence: a timer of its own looks 20 times a second whether the
// main loop still runs. If it has been stuck for 0.3 s the wheels are switched
// off, whatever it is waiting for; they start again gently when it is back.
volatile unsigned long loopBeat = 0;
volatile uint32_t loopStuck = 0;     // how often that happened
volatile uint32_t loopWorst = 0;     // ms, longest pause of the main loop
void wheelGuard(void *) {
  if (!loopBeat || millis() - loopBeat < 300 || (!outL && !outR)) return;
  outL = outR = 0;
  analogWrite(IN1, 0); analogWrite(IN2, 0); analogWrite(IN3, 0); analogWrite(IN4, 0);
  loopStuck = loopStuck + 1;
}
void startWheelGuard() {
  esp_timer_create_args_t a = {};
  a.callback = wheelGuard; a.name = "wheels";
  esp_timer_handle_t h;
  if (esp_timer_create(&a, &h) == ESP_OK) esp_timer_start_periodic(h, 50000);
}

// Why the chip last restarted; brownouts are counted across restarts.
const char *resetName = "?";
uint32_t brownouts = 0;

// One drive command from a button / key: d = f b l r s, s = speed (0 = keep).
void command(char d, int s, const char *from) {
  selfTest.stop();  // any button ends a running self-test
  if (strcmp(from, "timeout")) navOn = false;  // a person took over
  if (!d || !strchr("fblrsqezc", d)) { d = 's'; s = 0; }  // unknown: stop, keep speed
  if (s > 0) speed = constrain(s, MIN_PWM, MAX_PWM);
  if (d != hold.cmd) Serial.printf("cmd %c speed %d hold %d from %s\n", d, speed, hold.holdOn, from);
  hold.setCommand(d, headingNow(), headingOk(), speed);
  lastCmd = millis();
  applyDrive();
}

void sendStatus() {
  char j[800];
  bool lidarOn = millis() - lastScanMs < 1000;
  snprintf(j, sizeof j,
           "{\"t\":\"st\",\"hold\":%d,\"gaveUp\":%d,\"cmd\":\"%c\",\"tracking\":%d,\"err\":%.2f,\"lat\":%.3f,"
           "\"heading\":%.2f,\"u\":%.1f,\"ok\":%d,\"lidar\":%d,\"rms\":%.3f,\"ms\":%.1f,"
           "\"speed\":%d,\"trim\":%d,\"lf\":%.3f,\"lb\":%.3f,\"pin\":%d,\"gyro\":%d,\"lidarHeading\":%.2f,\"rst\":\"%s\",\"bo\":%u,\"up\":%lu,\"gb\":%.2f,\"rz\":%u,\"gs\":%.2f,\"L\":%d,\"R\":%d,\"test\":%d,\"pull\":%d,\"nav\":%d,\"front\":%.2f,\"spin\":%d,\"stuck\":%lu,\"worst\":%lu,\"skip\":%lu,\"drop\":%lu,\"cl\":%d}",
           hold.holdOn, hold.gaveUp, hold.cmd, hold.tracking, hold.err, hold.lateral, headingNow(), hold.u, sm.ok, lidarOn,
           sm.rms, sm.matchMs, speed, trim, hold.learned[0], hold.learned[1], lidarRx, gyro.present, sm.heading, resetName, brownouts, millis() / 1000, gyro.bias, gyro.rezeros, gyro.spread, outL, outR, selfTest.running, hold.pull, navOn,
           frontDist, hold.navSpin, (unsigned long)loopStuck, (unsigned long)loopWorst,
           (unsigned long)ws.skipped, (unsigned long)ws.dropped, ws.connectedClients());
  castText(j);
}

// Keep-straight values that can be changed over WiFi ("tune kp 3.5"), kept in
// flash. "tune reset" goes back to the ones in hold.h. Raise TUNE_VERSION when
// those change, so old saved values do not hide the new ones.
const int TUNE_VERSION = 2;
struct Tune { const char *name; float lo, hi; };
const Tune TUNES[] = {{"kp", 0, 12}, {"ki", 0, 8}, {"kd", 0, 3}, {"floor", 60, 160}, {"brake", 0, 4}};
void setTune(const char *name, float v) {
  if (!strcmp(name, "kp")) hold.kp = v;
  else if (!strcmp(name, "ki")) hold.ki = v;
  else if (!strcmp(name, "kd")) hold.kd = v;
  else if (!strcmp(name, "floor")) hold.minPwm = (int)v;
  else if (!strcmp(name, "brake")) hold.brakeGain = v;
}
void loadTunes() {
  bool cur = prefs.getInt("tunever", 0) == TUNE_VERSION;
  for (auto &t : TUNES) {
    if (!prefs.isKey(t.name)) continue;
    if (cur) setTune(t.name, constrain(prefs.getFloat(t.name, t.lo), t.lo, t.hi));
    else prefs.remove(t.name);
  }
  if (!cur) prefs.putInt("tunever", TUNE_VERSION);
}
void sendTunes() {
  char j[160];
  snprintf(j, sizeof j, "{\"t\":\"tune\",\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"floor\":%d,\"brake\":%.2f}",
           hold.kp, hold.ki, hold.kd, hold.minPwm, hold.brakeGain);
  castText(j);
  Serial.println(j);
}
void handleTune(const char *name, float v) {
  if (hold.cmd != 's' || selfTest.running) return;  // only while stopped
  if (!strcmp(name, "reset")) {
    for (auto &t : TUNES) prefs.remove(t.name);
    DriveHold d;
    if (gyro.present) d.gyroGains();
    hold.kp = d.kp; hold.ki = d.ki; hold.kd = d.kd; hold.minPwm = d.minPwm; hold.brakeGain = d.brakeGain;
  } else {
    for (auto &t : TUNES)
      if (!strcmp(name, t.name) && !isnan(v)) {
        v = constrain(v, t.lo, t.hi);
        setTune(name, v); prefs.putFloat(name, v);
      }
  }
  sendTunes();
}

// Runs the self-test wheels and reports each finished step.
void runSelfTest() {
  static bool was = false;
  int l, r;
  if (selfTest.running || was) {
    bool done = selfTest.tick(millis(), gyro.rate, gyro.heading, l, r);
    if (hold.cmd == 's') {  // else a button took over: its wheels stay
      targetL = l; targetR = r;
      if (!l && !r && (outL || outR)) { outL = outR = 0; drive(0, 0); }
    }
    if (done) {
      char j[200];
      snprintf(j, sizeof j, "{\"t\":\"cal\",\"i\":%d,\"n\":%d,\"L\":%d,\"R\":%d,\"rate\":%.2f,\"dist\":%.3f,\"gturn\":%.1f,\"lturn\":%.1f}",
               selfTest.rep.i, SelfTest::STEPS, selfTest.rep.l, selfTest.rep.r, selfTest.rep.rate, selfTest.rep.dist,
               selfTest.rep.gTurn, selfTest.rep.lTurn);
      castText(j);
      Serial.println(j);
    }
  }
  was = selfTest.running;
}

void handleCmd() {
  if (refuseRemote()) return;
  String d = server.arg("d");
  command(d.length() ? d[0] : 's', server.hasArg("s") ? server.arg("s").toInt() : 0,
          server.client().remoteIP().toString().c_str());
  server.send(200, "text/plain", "ok");
}

// GET /trim -> current value; GET /trim?v=N -> clamp, save to flash, echo it.
void handleTrim() {
  if (refuseRemote()) return;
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
  size_t len = packScan(lidar, ++seq, msg);
  if (len <= 2860) { ws.cast(false, msg, len); return; }
  // more points than fit without waiting: leave out every 8th
  static uint8_t small[2860];
  uint16_t n = msg[8] | msg[9] << 8, k = 0;
  memcpy(small, msg, 10);
  for (uint16_t i = 0; i < n && 10u + (k + 1) * 5u <= sizeof small; i++)
    if (i % 8 != 7) { memcpy(small + 10 + k * 5, msg + 10 + i * 5, 5); k++; }
  small[8] = k & 255; small[9] = k >> 8;
  ws.cast(false, small, 10 + k * 5);
}

// A full LiDAR turn arrived: send it, update heading, steer, report.
void onTurn() {
  lastScanMs = millis();
  if (ws.connectedClients() > 0) sendScan();
  static uint16_t ang[Ld19::MAX_PTS], dst[Ld19::MAX_PTS];
  int n = lidar.scanCount();
  for (int i = 0; i < n; i++) { ang[i] = lidar.scan()[i].angle; dst[i] = lidar.scan()[i].dist; }
  float d1 = 9, d2 = 9;  // two nearest points ahead: a single one may be noise
  for (int i = 0; i < n; i++) {
    if (dst[i] < 120 || dst[i] > 3000) continue;
    float a = (ang[i] * 0.01f - FRONT_AT) * 0.0174533f, d = dst[i] * 0.001f, ahead = d * cosf(a);
    if (ahead < 0.05f || fabsf(d * sinf(a)) > FRONT_HALF) continue;
    if (ahead < d1) { d2 = d1; d1 = ahead; } else if (ahead < d2) d2 = ahead;
  }
  frontDist = d2;
  hold.blocked = frontDist < (hold.blocked ? FRONT_STOP + 0.04f : FRONT_STOP);
  unsigned long t0 = micros();
  sm.update(ang, dst, n);
  sm.matchMs = (micros() - t0) / 1000.0f;
  if (sm.ok) selfTest.lidarPose(sm.posX, sm.posY, sm.heading);
  if (!gyro.present) {  // with a gyro, the gyro steers (see loop)
    hold.onHeading(sm.heading, sm.ok, millis() / 1000.0f, sm.epoch);
  }
  hold.onTravel(sm.step);  // how far it moved: keeps it on its line, not just parallel
  if (!gyro.present && hold.cmd != 's') applyDrive();
  if (ws.connectedClients() > 0) sendStatus();
}

uint32_t lidarBytes = 0;  // raw bytes seen on the LiDAR pin, for /lidar
void pumpLidar() {
  int avail = Serial1.available();
  lidarBytes += avail;
  while (avail-- > 0)
    if (lidar.feed(Serial1.read())) onTurn();
}

// GET /bench: run the scan matcher on a synthetic room on this chip and report
// time and the recovered rotation (test aid while no LiDAR is attached).
void handleBench() {
  if (refuseRemote()) return;
  static ScanMatcher b;
  b = ScanMatcher();
  static uint16_t ang[450], dst[450];
  auto room = [&](float rotDeg, float dy) {  // 4 x 5 m room, LiDAR at (0.5, -0.8 + dy)
    for (int i = 0; i < 450; i++) {
      float a = i * 0.8f, w;
      w = (90 + rotDeg - a) * 0.0174533f;
      float dx = cosf(w), dyy = sinf(w), px = 0.5f, py = -0.8f + dy, best = 99;
      if (dx > 1e-6f) best = fminf(best, (2 - px) / dx);
      if (dx < -1e-6f) best = fminf(best, (-2 - px) / dx);
      if (dyy > 1e-6f) best = fminf(best, (2.5f - py) / dyy);
      if (dyy < -1e-6f) best = fminf(best, (-2.5f - py) / dyy);
      ang[i] = lroundf(a * 100); dst[i] = (i % 7 == 3) ? 0 : (uint16_t)lroundf(best * 1000);
    }
  };
  // Smooth motion like a real car at 10 turns/s: turning 20 deg/s, 0.2 m/s.
  room(0, 0); b.update(ang, dst, 450);
  String out;
  float worst = 0, maxErr = 0;
  for (int k = 1; k <= 20; k++) {
    float rot = 2.0f * k, mv = 0.02f * k;
    room(rot, mv);
    unsigned long t0 = micros();
    bool ok = b.update(ang, dst, 450);
    float ms = (micros() - t0) / 1000.0f;
    worst = fmaxf(worst, ms);
    maxErr = fmaxf(maxErr, fabsf(b.heading - rot));
    if (k % 5 == 0)
      out += "turned " + String(rot, 1) + " deg, moved " + String(mv, 2) + " m -> heading " + String(b.heading, 2) +
             " deg, ok " + String(ok) + ", rms " + String(b.rms * 1000, 1) + " mm, " + String(ms, 1) + " ms\n";
  }
  out += "worst match time " + String(worst, 1) + " ms, worst heading error " + String(maxErr, 2) + " deg, keyframes " +
         String(b.keyframes) + "\n";
  server.send(200, "text/plain", out);
}

// GET /pinprobe: detach the LiDAR UART, sample GPIO18 20000 times with
// the pull-down on and then the pull-up on. A LiDAR TX toggles (both levels
// seen); a supply wire stays high, ground stays low, an open pin follows the pull.
void handlePinProbe() {
  if (refuseRemote()) return;
  int pin = lidarRx;  // only the LiDAR pin: others are motors / I2C
  Serial1.end();
  String r = "GPIO" + String(pin) + ":\n";
  for (int pass = 0; pass < 2; pass++) {
    pinMode(pin, pass == 0 ? INPUT_PULLDOWN : INPUT_PULLUP);
    delay(5);
    long hi = 0, edges = 0; int prev = digitalRead(pin);
    for (int i = 0; i < 20000; i++) { int v = digitalRead(pin); hi += v; edges += v != prev; prev = v; }
    r += String(pass == 0 ? "  pull-down: " : "  pull-up:   ") + String(hi * 100 / 20000) + "% high, " + String(edges) + " changes\n";
  }
  Serial1.begin(230400, SERIAL_8N1, lidarRx, -1);
  server.send(200, "text/plain; charset=utf-8", r);
}

void handleLidarStatus() {
  if (refuseRemote()) return;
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
           lidarRx, (unsigned long)lidarBytes, (unsigned long)lidar.scans, hz, lidar.speed(), lidar.scanCount(), valid,
           (unsigned long)lidar.packets, (unsigned long)lidar.crcErrors, ws.connectedClients());
  server.send(200, "text/plain; charset=utf-8", out);
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopAll();
  Serial.begin(115200);
  prefs.begin("car", false);
  esp_reset_reason_t rr = esp_reset_reason();
  resetName = rr == ESP_RST_BROWNOUT ? "brownout" : rr == ESP_RST_POWERON ? "power-on" : rr == ESP_RST_SW ? "software"
            : rr == ESP_RST_PANIC ? "crash" : rr == ESP_RST_EXT ? "reset-pin" : (rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) ? "watchdog" : "other";
  brownouts = prefs.getUInt("brownouts", 0) + (rr == ESP_RST_BROWNOUT ? 1 : 0);
  if (rr == ESP_RST_BROWNOUT) prefs.putUInt("brownouts", brownouts);
  Serial.printf("reset reason: %s, brownouts so far %u\n", resetName, brownouts);
  // gyro first, while the car is surely standing still (bias calibration)
  if (gyro.begin(GYRO_SDA, GYRO_SCL)) {
    hold.gyroGains();
    Serial.printf("gyro found (WHO_AM_I 0x%02X), bias %.2f deg/s (spread %.2f)\n", gyro.whoami, gyro.bias, gyro.bootSpread);
  }
  else Serial.println("no gyro on GPIO5/6, keep-straight uses the LiDAR");
  trim = constrain(prefs.getInt("trim", 0), -TRIM_MAX, TRIM_MAX);
  if (prefs.getUChar("wheelmap", 0) < 3) {
    // The saved trim dates from before the front/back and left/right fixes
    // and slowed the wrong wheel (the car pulled right on 2026-12-20): start
    // from 0, keep-straight takes care of the rest.
    trim = 0;
    prefs.putInt("trim", trim);
    prefs.putUChar("wheelmap", 3);
  }
  if (prefs.getUChar("wheelmap", 0) < 4) {
    // Recorded 2026-12-20: trim 11 slowed the right wheel, which is the weak
    // one going forward, and the learned difference had piled up on top of
    // it. Keep-straight learns the motors itself now: start both from 0.
    trim = 0; prefs.putInt("trim", 0);
    prefs.putFloat("learnF", 0); prefs.putFloat("learnB", 0);
    prefs.putUChar("wheelmap", 4);
  }
  Serial.printf("trim %d (from flash)\n", trim);
  // motor difference keep-straight learned on earlier drives
  loadTunes();
  hold.learned[0] = constrain(prefs.getFloat("learnF", 0), -hold.maxLearned, hold.maxLearned);
  hold.learned[1] = constrain(prefs.getFloat("learnB", 0), -hold.maxLearned, hold.maxLearned);
  Serial.printf("learned motor difference: forward %+.3f, backward %+.3f\n", hold.learned[0], hold.learned[1]);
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
    WiFi.setTxPower(WIFI_POWER_11dBm);  // less current per burst; plenty for one home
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

  auto page = [] {
    if (refuseRemote()) return;
    Serial.printf("page opened from %s\n", server.client().remoteIP().toString().c_str());
    server.send_P(200, "text/html; charset=utf-8", APP_PAGE);
  };
  server.on("/", page);
  server.on("/view", page);
  server.on("/cmd", handleCmd);
  server.on("/trim", handleTrim);
  server.on("/lidar", handleLidarStatus);
  server.on("/pinprobe", handlePinProbe);
#ifdef OTA_PASS
  static HTTPUpdateServer updater;   // wireless firmware update, user "car", password in secrets.h
  updater.setup(&server, "/update", "car", OTA_PASS);
#endif
  server.on("/bench", handleBench);
  server.begin();
  ws.begin();
  startWheelGuard();
  // Text messages from the page: "cmd <f|b|l|r|s|q|e|z|c> <speed>", "hold <0|1>".
  ws.onEvent([](uint8_t num, WStype_t type, uint8_t *data, size_t len) {
    if (type == WStype_CONNECTED) {
      ws.fresh(num);
      IPAddress ip = ws.remoteIP(num);
      if (!isLocal(ip)) { Serial.printf("ws refused %s\n", ip.toString().c_str()); ws.disconnect(num); return; }
      Serial.printf("ws client %u connected from %s\n", num, ip.toString().c_str());
      sendStatus();
    }
    if (type == WStype_DISCONNECTED) Serial.printf("ws client %u left\n", num);
    if (type == WStype_TEXT && isLocal(ws.remoteIP(num))) {
      char msg[40];
      size_t n = len < sizeof msg - 1 ? len : sizeof msg - 1;
      memcpy(msg, data, n); msg[n] = 0;
      char c; int v; char name[12]; float fv = NAN; int sp;
      if (sscanf(msg, "cmd %c %d", &c, &v) == 2) command(c, v, "ws");
      else if (!strcmp(msg, "nav on")) { if (gyro.present && !selfTest.running) { command('s', 0, "nav"); navOn = true; } }
      else if (!strcmp(msg, "nav off")) command('s', 0, "nav");
      else if (navOn && sscanf(msg, "nav %f %d %d", &fv, &v, &sp) == 3) {
        speed = constrain(sp, MIN_PWM, MAX_PWM);
        hold.setNav(fv, constrain(v, -1, 1), gyro.heading, speed);
        lastCmd = millis();
        applyDrive();
      }
      else if (!strcmp(msg, "selftest start")) { if (hold.cmd == 's') selfTest.start(millis()); }
      else if (!strcmp(msg, "selftest")) selfTest.keepAlive(millis());
      else if (sscanf(msg, "tune %11s %f", name, &fv) >= 1) handleTune(name, fv);
      else if (sscanf(msg, "hold %d", &v) == 1) {
        hold.holdOn = v != 0;
        hold.gaveUp = false;
        Serial.printf("keep straight %s\n", hold.holdOn ? "ON" : "off");
        sendStatus();
      }
    }
  });
  Serial1.setRxBufferSize(4096);  // ~170 ms of LiDAR data at 230400 baud
  Serial1.begin(230400, SERIAL_8N1, lidarRx, -1);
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
  unsigned long now = millis();
  if (loopBeat && now - loopBeat > loopWorst) loopWorst = now - loopBeat;
  loopBeat = now;
  pumpLidar();
  ws.loop();
  server.handleClient();
  wifiHousekeeping();
  if (millis() - lastCmd > 400 && hold.cmd != 's') command('s', 0, "timeout");
  gyro.update(hold.cmd == 's' && targetL == 0 && targetR == 0, sm.ok && millis() - lastScanMs < 300, sm.heading);
  runSelfTest();
  if (hold.cmd == 'n' && millis() - lastScanMs > 300) hold.blocked = true;  // blind: do not drive forward
  if (gyro.present) {  // steer from the gyro at 50 Hz
    static unsigned long lastG = 0;
    if (millis() - lastG >= 20) {
      lastG = millis();
      hold.onHeading(gyro.heading, true, millis() / 1000.0f, 0);
      if (hold.cmd != 's') applyDrive();
    }
  } else if ((hold.u != 0 || (hold.diag && !hold.diagGo)) && millis() - lastScanMs > 300) {
    hold.lostHeading(); applyDrive();  // LiDAR gap: no stale steering, a corner finishes as an arc
  }
  rampWheels();
  if (hold.learnedChanged && hold.cmd == 's') {  // keep what keep-straight learned (only when stopped)
    hold.learnedChanged = false;
    prefs.putFloat("learnF", hold.learned[0]); prefs.putFloat("learnB", hold.learned[1]);
    Serial.printf("learned motor difference saved: forward %+.3f, backward %+.3f\n", hold.learned[0], hold.learned[1]);
  }
  static unsigned long lastSt = 0;  // status even without LiDAR, for the page
  if (millis() - lastSt > 500) { lastSt = millis(); if (ws.connectedClients() > 0 && millis() - lastScanMs > 500) sendStatus(); }
  delay(2);
}
