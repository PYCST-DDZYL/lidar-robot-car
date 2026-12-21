// Self-test: runs both wheels through fixed PWM pairs (each forward, then the
// same backward, so the car stays about where it is) and reports how fast the
// car turned (gyro) and how far it went (LiDAR). Open loop, keep-straight is
// not involved. ~35 s, needs about 1 m of free floor all round. The page (or a
// PC) sends "selftest start" once and then keeps sending "selftest": silence
// for KEEPALIVE_MS stops the car, and so does any drive button. A late
// keep-alive never starts it again. No Arduino deps.
#pragma once
#include <math.h>
#include <stdint.h>

class SelfTest {
 public:
  struct Step { int l, r; };
  // rate: steady turn rate (gyro, deg/s); dist: m from start to end (LiDAR);
  // gTurn / lTurn: whole turn of the step by gyro / by LiDAR, deg
  struct Report { int i, l, r; float rate, dist, gTurn, lTurn; };
  static const uint32_t DRIVE_MS = 900, SETTLE_MS = 400, PAUSE_MS = 500, KEEPALIVE_MS = 600;
  static const int PAIRS = 12, STEPS = PAIRS * 2;

  bool running = false;
  Report rep;  // valid when tick() returned true

  static Step step(int i) {
    static const Step P[PAIRS] = {{160, 160}, {200, 200}, {255, 255},   // equal power
                                  {120, 255}, {90, 255}, {90, 200},     // right pushes harder
                                  {255, 120}, {255, 90},                // left pushes harder
                                  {0, 160}, {0, 255}, {160, 0}, {255, 0}};  // one wheel alone
    Step s = P[i / 2];
    if (i % 2) { s.l = -s.l; s.r = -s.r; }
    return s;
  }
  void start(uint32_t now) {
    if (running) return;
    running = true; pause = true; i = 0; t0 = alive = now; sum = 0; n = 0;
  }
  void keepAlive(uint32_t now) { alive = now; }
  void stop() { running = false; }
  void lidarPose(float px, float py, float heading) { x = px; y = py; lh = heading; }

  // Call often. Sets the wheel PWMs; true when a step just ended (see rep).
  bool tick(uint32_t now, float yawRate, float gyroHeading, int &l, int &r) {
    l = r = 0;
    if (!running) return false;
    if (now - alive > KEEPALIVE_MS) { stop(); return false; }
    if (pause) {
      if (now - t0 < (i == 0 ? 2000 : PAUSE_MS)) return false;  // first: stand still, gyro re-zero
      if (i > 0) {
        // the LiDAR lags by a turn, so the distance is read after the pause
        Step d = step(i - 1);
        rep.i = i - 1; rep.l = d.l; rep.r = d.r; rep.rate = n ? sum / n : 0;
        rep.dist = sqrtf((x - x0) * (x - x0) + (y - y0) * (y - y0));
        rep.gTurn = gyroHeading - gh0; rep.lTurn = lh - lh0;
      }
      bool had = i > 0;
      sum = 0; n = 0; x0 = x; y0 = y; gh0 = gyroHeading; lh0 = lh;
      if (i >= STEPS) { stop(); return had; }
      pause = false; t0 = now;
      return had;
    }
    if (now - t0 >= DRIVE_MS) { pause = true; t0 = now; i++; return false; }
    if (now - t0 >= SETTLE_MS) { sum += yawRate; n++; }
    Step s = step(i);
    l = s.l; r = s.r;
    return false;
  }

 private:
  int i = 0, n = 0;
  uint32_t t0 = 0, alive = 0;
  bool pause = true;
  float sum = 0, x = 0, y = 0, lh = 0, x0 = 0, y0 = 0, gh0 = 0, lh0 = 0;
};
