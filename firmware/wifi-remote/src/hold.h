// Drive mixing + "keep straight" (heading hold), no Arduino deps.
//
// Forward/backward: when the command starts, the current heading is locked
// as the target. With hold on, every new heading (one per LiDAR turn) sets a
// correction u that speeds one wheel up and slows the other to steer back.
// Turning (left/right, and the arcs q/e/z/c = forward-left/-right,
// back-left/-right, where the inner wheel stops) is never corrected; the heading when a straight move
// starts again becomes the new target. The deviation is tracked with hold on
// or off, so both can be compared.
#pragma once
#include <math.h>
#include <stdlib.h>

struct Wheels { int left, right; };  // signed PWM, + = car forward

class DriveHold {
 public:
  // tuning
  // A 13 cm wheelbase turns fast: ~17 deg/s per 6 PWM of difference, and the
  // heading comes 10x a second, so the gain must stay small to not oscillate.
  float kp = 1.5f;        // PWM per degree of error
  float kd = 0.08f;       // PWM per (degree/second) of heading rate
  float ki = 1.2f;        // PWM per (degree*second): removes the steady offset
  float maxI = 30;        // integral part limit, PWM
  int maxCorr = 40;       // |u| limit, PWM
  float giveUpDeg = 25;   // hold switches itself off past this (wrong sign / stuck)
  int minPwm = 120, maxPwm = 255;

  bool holdOn = false;
  bool gaveUp = false;     // set when hold turned itself off
  char cmd = 's';          // f b l r s, arcs q e z c
  float target = 0;        // locked heading, deg
  float err = 0;           // heading - target, deg (+ = drifted left)
  bool tracking = false;   // a straight move with a valid target
  float u = 0;             // current correction, PWM

  // New command from the user. heading = latest heading estimate.
  void setCommand(char c, float heading, bool headingOk) {
    bool straight = (c == 'f' || c == 'b');
    bool wasStraight = (cmd == 'f' || cmd == 'b');
    if (straight && (!wasStraight || c != cmd)) {
      // Lock on the 2nd fresh heading, not now: the last one is up to 0.1 s
      // old and a turn may still be smeared into the current LiDAR turn.
      tracking = false; settle = 2;
      u = 0; lastErr = 0; lastT = -1; integ = 0;
    }
    if (!straight) { tracking = false; u = 0; }
    cmd = c;
  }

  // New heading estimate at time t (seconds). ok = match trusted. epoch =
  // ScanMatcher::epoch: when it changes the heading jumped, so re-lock.
  void onHeading(float heading, bool ok, float t, unsigned epoch = 0) {
    if (epoch != lastEpoch) { lastEpoch = epoch; tracking = false; settle = 1; }
    if (!(cmd == 'f' || cmd == 'b')) return;
    if (!ok) { u = 0; return; }   // no trusted heading: drive uncorrected
    if (!tracking) {
      if (settle > 0 && --settle > 0) return;
      target = heading; tracking = true; lastT = -1; lastErr = 0; integ = 0;
    }
    err = wrap(heading - target);
    float dt = (lastT >= 0 && t > lastT) ? t - lastT : 0;
    float rate = dt > 0 ? (err - lastErr) / dt : 0;
    lastErr = err; lastT = t;
    if (!holdOn) { u = 0; integ = 0; return; }
    if (fabsf(err) > giveUpDeg) { holdOn = false; gaveUp = true; u = 0; integ = 0; return; }
    integ += ki * err * dt;
    if (integ > maxI) integ = maxI;
    if (integ < -maxI) integ = -maxI;
    float v = kp * err + kd * rate + integ;
    u = v > maxCorr ? maxCorr : (v < -maxCorr ? -maxCorr : v);
  }

  // Wheel PWM for the current command. speed = slider value, trim = straight
  // calibration in % (<0 slows left, >0 slows right; straight moves only).
  Wheels wheels(int speed, int trim) const {
    int s = speed, t = speed * 3 / 4;
    switch (cmd) {
      case 'f': case 'b': {
        float l = s * (100 - (trim < 0 ? -trim : 0)) / 100.0f;
        float r = s * (100 - (trim > 0 ? trim : 0)) / 100.0f;
        // u > 0: drifted left, turn right: left wheel faster, right slower
        l += u; r -= u;
        // keep both inside [minPwm, maxPwm], keeping their difference
        float lo = l < r ? l : r, hi = l > r ? l : r;
        if (lo < minPwm) { l += minPwm - lo; r += minPwm - lo; }
        if (hi > maxPwm) { float d = (l > r ? l : r) - maxPwm; l -= d; r -= d; }
        if (l < minPwm) l = minPwm;
        if (r < minPwm) r = minPwm;
        int sign = cmd == 'f' ? 1 : -1;
        // backward: same left-right difference turns the car the same way
        if (sign < 0) { float tmp = l; l = r; r = tmp; }
        return {sign * (int)lroundf(l), sign * (int)lroundf(r)};
      }
      case 'l': return {-t, t};
      case 'r': return {t, -t};
      // arcs: inner wheel stops, outer wheel at speed (half speed would fall
      // under the PWM where the motors stall)
      case 'q': return {0, s};    // forward-left
      case 'e': return {s, 0};    // forward-right
      case 'z': return {0, -s};   // back-left: rear swings left
      case 'c': return {-s, 0};   // back-right
      default: return {0, 0};
    }
  }

  static float wrap(float a) {
    while (a > 180) a -= 360;
    while (a < -180) a += 360;
    return a;
  }

 private:
  float lastErr = 0, lastT = -1, integ = 0;
  int settle = 0;  // fresh headings to wait for before locking
  unsigned lastEpoch = 0;
};
