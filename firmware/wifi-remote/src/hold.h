// Drive mixing + "keep straight" (heading hold), no Arduino deps.
//
// Forward/backward: when the command starts, the current heading is locked
// as the target. With hold on, every new heading (one per LiDAR turn) sets a
// correction u that speeds one wheel up and slows the other to steer back.
// Left/right spin in place and are never corrected; the heading when a
// straight move starts again becomes the new target. The deviation is
// tracked with hold on or off, so both can be compared.
//
// The integral part of the correction is what the two motors differ by. At
// the end of every straight move it is remembered per direction (as a share
// of the speed), so the next move starts with it instead of drifting while it
// is learned again; main.cpp keeps it in flash.
//
// Sideways: onTravel() gets how far the car moved (LiDAR) and adds up how far
// it went off the line it started on, from the heading error (shown on the
// page). No extra steering: the integral part already brings the car back
// onto its line after a kick (sim: under 1 cm), aiming at it did not help.
//
// Corners q/e/z/c (forward-left/-right, back-left/-right) go that way: with a
// heading, the car spins 45 deg on the spot (q, c: left; e, z: right; backing
// toward the rear-left means pointing the nose front-right) and then drives
// straight forward / backward on that new heading, steered like f/b. Without
// a heading they fall back to an arc (inner wheel stopped).
//
// Nav 'n' (the PC drives, pc/live-map): "face this heading and drive". The PC
// only says where to point, a few times a second; the car turns there on the
// spot when it is far off and steers to it while driving. So WiFi delays do
// not matter, and when something drags the car round it simply turns back.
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
  // Cheap TT motors can differ by a third: the limits leave room for that.
  // With the MPU6050 the heading comes 50x a second and its rate is clean, so
  // it reacts hard and at once: the moment the nose starts to turn, the
  // faster wheel is slowed (gyroGains, called by main.cpp).
  // The gyro heading is never stale, so the move locks the moment it is
  // pressed (or, still turning from a spin, the moment that turn is stopped).
  // Recorded on the real car (2026-12-20): giving up at 25 deg let it spin
  // 100 deg, and backward swung ±15 deg. So with the gyro: never give up, more
  // damping (kd). Both wheels keep running.
  // 2026-12-21: measured ~1.3 deg/s of turn per PWM of u, 0.3-0.5 s lag; a
  // start after reversing (caster flips) pushed the nose ~10 deg at kp 4.
  void gyroGains() {
    kp = 6.0f; kd = 1.3f; ki = 3.0f; lockAtPress = true;
    giveUpDeg = 1e9f; maxCorr = 100; maxI = 90; maxLearned = 0.5f;
  }
  bool lockAtPress = false;
  float stillRate = 15;     // deg/s: turning slower than this counts as not turning
  float brakeGain = 1.0f;   // PWM per deg/s, stopping a leftover turn before locking
  float maxI = 60;        // integral part limit, PWM
  int maxCorr = 70;       // |u| limit, PWM
  float giveUpDeg = 25;   // past this the current move goes uncorrected (wrong sign / stuck)
  float maxLearned = 0.35f;  // learned motor difference limit, share of speed
  int minPwm = 120, maxPwm = 255;  // minPwm: slowest the slower wheel gets
  static const int SPIN_MIN = 120;   // spins on the spot need at least this to start

  bool holdOn = true;      // on from boot; the page switch turns it off for comparisons
  bool gaveUp = false;     // the current move went past giveUpDeg; cleared by the next move
  int pull = 0;            // full correction for 0.6 s and still not coming back:
                           // -1 = something drags the car right, +1 = left; cleared by the next command
  float learned[2] = {0, 0};  // motor difference, share of speed: [0] forward, [1] backward
  bool learnedChanged = false;  // main.cpp saves it and clears this
  char cmd = 's';          // f b l r s, arcs q e z c
  float target = 0;        // locked heading, deg
  float lineHeading = 0;   // heading when the move locked, deg
  float lateral = 0;       // m, + = car is left of the line it started on
  float err = 0;           // heading - target, deg (+ = drifted left)
  bool tracking = false;   // a straight move with a valid target
  float u = 0;             // current correction, PWM
  bool diag = false;       // a corner move steered by heading (else: arc)
  bool diagGo = false;     // corner move: false = spinning to target, true = driving
  float diagDeg = 45;      // how far a corner turns
  float diagTol = 6;       // spin until this close, deg

  int navMode = 0;         // nav: 1 forward, -1 backward, 0 only turn
  bool navSpin = false;    // nav: turning on the spot
  bool blocked = false;    // nav: something close in front (main.cpp): forward waits
  float navCoast = 0.08f;  // s: how long a spin runs on after the wheels stop

  // Nav order from the PC: heading to face (same zero as onHeading), mode, speed.
  void setNav(float to, int mode, float heading, int speed) {
    if (cmd != 'n') {
      learn(); pull = 0; satT = -1; diag = false; tracking = false; waitStill = false;
      cmd = 'n'; navSpin = false; navMode = 2;  // 2: none yet, so the mode below counts as new
      target = to; u = 0;
    }
    spd = speed;
    lastErr = wrap(lastErr + wrap(target - to));  // a new target is not a turn of the car
    target = to;
    err = wrap(heading - target);
    if (mode != navMode) {
      navMode = mode; lastT = -1; satT = -1;
      if (mode) seed(mode > 0 ? 0 : 1);
      if (fabsf(err) > (mode ? 20 : 8)) navSpin = true;
    }
  }

  // New command from the user. heading = latest heading estimate, speed = PWM.
  void setCommand(char c, float heading, bool headingOk, int speed = 150) {
    bool corner = c == 'q' || c == 'e' || c == 'z' || c == 'c';
    if (c != cmd) { learn(); pull = 0; satT = -1; }
    spd = speed > 0 ? speed : 150;
    if (corner && c != cmd) {
      diag = headingOk;
      diagGo = false;
      // q forward-left, c back-right: nose left (+); e, z: nose right (-)
      target = wrap(heading + ((c == 'q' || c == 'c') ? diagDeg : -diagDeg));
      err = wrap(heading - target);
      tracking = false; u = 0; lastErr = 0; lastT = -1; integ = 0; gaveUp = false;
    }
    if (!corner) diag = false;
    bool straight = (c == 'f' || c == 'b');
    bool wasStraight = (cmd == 'f' || cmd == 'b');
    if (straight && (!wasStraight || c != cmd)) {
      // Lock on the 2nd fresh heading, not now: the last one is up to 0.1 s
      // old and a turn may still be smeared into the current LiDAR turn.
      tracking = false; settle = 2; gaveUp = false;
      lastErr = 0; lastT = -1;
      seed(c == 'f' ? 0 : 1);  // known motor difference from the first moment
      if (lockAtPress && headingOk) {
        pressT = -1; waitStill = true; cleanStart = fabsf(yawRate) < stillRate;
        if (cleanStart) lock(heading);
      }
    }
    if (!straight && !corner) { tracking = false; u = 0; }
    cmd = c;
  }

  // New heading estimate at time t (seconds). ok = match trusted. epoch =
  // ScanMatcher::epoch: when it changes the heading jumped, so re-lock.
  void onHeading(float heading, bool ok, float t, unsigned epoch = 0) {
    if (ok) {
      if (rateT >= 0 && t > rateT) yawRate += 0.5f * ((heading - lastHeading) / (t - rateT) - yawRate);
      rateT = t; lastHeading = heading;
    }
    if (tracking && lockT < 0) lockT = t;
    if (waitStill && !tracking && (cmd == 'f' || cmd == 'b') && ok) {
      // still turning from a spin: stop that turn first, then lock
      if (pressT < 0) pressT = t;
      if (fabsf(yawRate) < stillRate || t - pressT > 0.6f) { lock(heading); lockT = t; }
      else {
        float v = brakeGain * yawRate;  // turning left (+): u > 0 turns it right
        u = clampTo(v, corrLimit());
        return;
      }
    }
    if (epoch != lastEpoch) { lastEpoch = epoch; tracking = false; settle = 1; diag = false; }
    if (diag) {
      if (!ok) { lostHeading(); return; }
      err = wrap(heading - target);
      if (!diagGo) {
        if (fabsf(err) > diagTol) return;  // still spinning
        diagGo = true; tracking = true; lastT = -1; lastErr = err; lockT = t;
        lineHeading = target; lateral = 0;
        seed(dirOf(cmd));
      }
      steer(t);
      return;
    }
    if (cmd == 'n') {
      if (!ok) { u = 0; navSpin = false; return; }
      err = wrap(heading - target);
      if (navSpin) {  // stop early: it turns on for a moment
        if (fabsf(err) < 5 || err * (err + yawRate * navCoast) <= 0) {
          navSpin = false; lastT = -1; lastErr = err;
          if (navMode) seed(navMode > 0 ? 0 : 1);
        }
      } else if (fabsf(err) > (navMode ? 30 : 8) && fabsf(yawRate) < 60) navSpin = true;
      if (navSpin || !navMode || (blocked && navMode > 0)) { u = 0; lastT = -1; }
      else steer(t);
      return;
    }
    if (!(cmd == 'f' || cmd == 'b')) return;
    if (!ok) { u = 0; return; }   // no trusted heading: drive uncorrected
    if (!tracking) {
      if (settle > 0 && --settle > 0) return;
      target = heading; tracking = true; lastT = -1; lastErr = 0; lockT = t;
      lineHeading = heading; lateral = 0;
    }
    err = wrap(heading - target);
    steer(t);
  }

  // Largest correction the wheels can really make: one at minPwm, one at maxPwm.
  float corrLimit() const {
    float w = (maxPwm - minPwm) / 2.0f;
    return maxCorr < w ? maxCorr : w;
  }
  static float clampTo(float v, float lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

  // PID on err (deg) toward target, sets u.
  void steer(float t) {
    float dt = (lastT >= 0 && t > lastT) ? t - lastT : 0;
    float rate = dt > 0 ? (err - lastErr) / dt : 0;
    lastErr = err; lastT = t;
    if (!holdOn || gaveUp) { u = 0; integ = 0; return; }
    if (fabsf(err) > giveUpDeg) { gaveUp = true; u = 0; integ = 0; return; }
    float lim = corrLimit(), step = ki * err * dt;
    float v = kp * err + kd * rate + integ;
    // at the limit, do not wind the integral up further: it would swing back
    if (!((v > lim && step > 0) || (v < -lim && step < 0))) integ += step;
    integ = clampTo(integ, maxI < lim ? maxI : lim);
    u = clampTo(kp * err + kd * rate + integ, lim);
    // at the limit: is it helping? (caster stuck, wheel slipping, weak battery)
    if (fabsf(u) < lim - 0.5f || fabsf(err) < 4) satT = -1;
    else if (satT < 0) { satT = t; satErr = fabsf(err); }
    else if (t - satT > 0.6f) {
      if (fabsf(err) > satErr - 3) pull = err < 0 ? -1 : 1;
      satT = t; satErr = fabsf(err);
    }
  }

  // The car moved ds metres (LiDAR, since the last call): add the sideways part.
  void onTravel(float ds) {
    bool straight = cmd == 'f' || cmd == 'b' || (diag && diagGo);
    if (!straight || !tracking || ds <= 0 || ds > 0.2f) return;
    float sgn = dirOf(cmd) == 0 ? 1 : -1;  // backing up with the nose left moves the car right
    lateral += sgn * ds * sinf(wrap(lastHeading - lineHeading) * 0.0174533f);
    if (lateral > 0.3f) lateral = 0.3f;
    if (lateral < -0.3f) lateral = -0.3f;
  }

  void lock(float heading) {
    target = lineHeading = heading; err = 0; lateral = 0; lastErr = 0; lastT = -1;
    tracking = true; lockT = -1; waitStill = false;
  }

  // 0 = forward, 1 = backward, for a straight move or a corner's drive phase
  static int dirOf(char c) { return (c == 'f' || c == 'q' || c == 'e') ? 0 : 1; }

  // Start a straight move with the remembered motor difference.
  void seed(int d) {
    integ = holdOn ? clampTo(learned[d] * spd, maxI < corrLimit() ? maxI : corrLimit()) : 0;
    u = integ;
  }

  // A straight move ends: remember what the integral settled on. Only after
  // a second of tracking with hold on, so it had time to settle.
  void learn() {
    bool straight = cmd == 'f' || cmd == 'b' || (diag && diagGo);
    if (!straight || !tracking || !holdOn || gaveUp || lastT - lockT < 1.0f) return;
    if (fabsf(u) >= corrLimit() - 0.5f) return;  // at the limit (a wheel lost its grip or power): not a fair sample
    if (lockAtPress && !cleanStart && !diag) return;  // started mid-turn: not a fair sample
    int d = dirOf(cmd);
    float v = learned[d] + 0.3f * (integ / spd - learned[d]);
    if (v > maxLearned) v = maxLearned;
    if (v < -maxLearned) v = -maxLearned;
    if (fabsf(v - learned[d]) > 0.005f) { learned[d] = v; learnedChanged = true; }
  }

  // A heading was lost mid-corner (LiDAR gap): finish it as an arc.
  void lostHeading() { if (diag && !diagGo) diag = false; u = 0; }

  // Wheel PWM for the current command. speed = slider value, trim = straight
  // calibration in % (<0 slows left, >0 slows right; straight moves only).

  Wheels wheels(int speed, int trim) const {
    int s = speed, t = speed * 3 / 4;
    if (t < SPIN_MIN) t = SPIN_MIN;
    char m = cmd;
    if (diag) {
      if (!diagGo) return err < 0 ? Wheels{-t, t} : Wheels{t, -t};  // err < 0: target is to the left
      m = (cmd == 'q' || cmd == 'e') ? 'f' : 'b';
    }
    if (cmd == 'n') {
      if (navSpin) return err < 0 ? Wheels{-t, t} : Wheels{t, -t};
      if (navMode == 0 || (navMode > 0 && blocked)) return {0, 0};
      m = navMode > 0 ? 'f' : 'b';
    }
    switch (m) {
      case 'f': case 'b': {
        float l = s * (100 - (trim < 0 ? -trim : 0)) / 100.0f;
        float r = s * (100 - (trim > 0 ? trim : 0)) / 100.0f;
        // u > 0: drifted left, turn right: left wheel faster, right slower
        l += u; r -= u;
        // keep both inside [minPwm, maxPwm], keeping their difference
        float lo = l < r ? l : r, hi = l > r ? l : r;
        if (lo < minPwm) { l += minPwm - lo; r += minPwm - lo; }
        hi = l > r ? l : r;  // after the shift up: it can now be over maxPwm
        if (hi > maxPwm) { l -= hi - maxPwm; r -= hi - maxPwm; }
        if (l > maxPwm) l = maxPwm;
        if (r > maxPwm) r = maxPwm;
        if (l < minPwm) l = minPwm;
        if (r < minPwm) r = minPwm;
        int sign = m == 'f' ? 1 : -1;
        // backward: same left-right difference turns the car the same way
        if (sign < 0) { float tmp = l; l = r; r = tmp; }
        return {sign * (int)lroundf(l), sign * (int)lroundf(r)};
      }
      case 'l': return {-t, t};
      case 'r': return {t, -t};
      // corners without a heading: arcs, inner wheel stops, outer wheel at
      // speed (half speed would fall under the PWM where the motors stall)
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
  float lastErr = 0, lastT = -1, integ = 0, lockT = 0, lastHeading = 0;
  float satT = -1, satErr = 0;                 // since when u is at its limit, error then
  float yawRate = 0, rateT = -1, pressT = -1;  // deg/s, from successive headings
  bool waitStill = false, cleanStart = true;
  int spd = 150;
  int settle = 0;  // fresh headings to wait for before locking
  unsigned lastEpoch = 0;
};
