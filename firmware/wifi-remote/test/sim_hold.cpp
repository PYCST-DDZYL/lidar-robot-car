#include <cstring>
// PC simulation of "keep straight": simulated car + simulated LiDAR, using the
// real scanmatch.h and hold.h. Build and run from this folder:
//   g++ -std=gnu++11 -O2 -I../src sim_hold.cpp -o sim_hold && ./sim_hold
#define _USE_MATH_DEFINES
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
#include <cstdlib>
#include "scanmatch.h"
#include "hold.h"
#include "selftest.h"

struct Seg { double x1, y1, x2, y2; };
static std::vector<Seg> room;
static void box(double x0, double y0, double x1, double y1) {
  room.push_back({x0, y0, x1, y0}); room.push_back({x1, y0, x1, y1});
  room.push_back({x1, y1, x0, y1}); room.push_back({x0, y1, x0, y0});
}

// Ray from (px,py) in world direction th (CCW from +x); distance to nearest wall.
static double cast(double px, double py, double th) {
  double dx = cos(th), dy = sin(th), best = 1e9;
  for (auto &s : room) {
    double ex = s.x2 - s.x1, ey = s.y2 - s.y1, den = dx * ey - dy * ex;
    if (fabs(den) < 1e-12) continue;
    double t = ((s.x1 - px) * ey - (s.y1 - py) * ex) / den;
    double u = ((s.x1 - px) * dy - (s.y1 - py) * dx) / den;
    if (t > 0 && u >= 0 && u <= 1 && t < best) best = t;
  }
  return best;
}

struct Car { double x, y, psi; };  // psi: CCW, car forward direction in world
static std::mt19937 rng(1);

// One LD19-style turn: angles clockwise from LiDAR 0 deg, mounted at mountDeg
// (CCW) from car forward.
static int scan(const Car &c, double mountDeg, uint16_t *ang, uint16_t *dist) {
  std::normal_distribution<double> noise(0, 0.008);
  std::uniform_real_distribution<double> uni(0, 1);
  int n = 0;
  double zero = c.psi + mountDeg * M_PI / 180;  // world direction of LiDAR 0 deg
  for (int i = 0; i < 450; i++) {
    double a = i * 0.8;                          // deg, clockwise
    double d = cast(c.x, c.y, zero - a * M_PI / 180) + noise(rng);
    ang[n] = (uint16_t)lround(a * 100);
    dist[n] = (d > 12 || uni(rng) < 0.03) ? 0 : (uint16_t)lround(d * 1000);
    n++;
  }
  return n;
}

// Wheel speed m/s from PWM: dead below 100, linear to vmax at 255.
static double VMAX = 0.5, LEFT_GAIN = 0.90, TAU = 0.1, KICK = 0;
static double RIGHT_GAIN_F = 1.0, RIGHT_DEAD = 100;  // right motor weaker / stickier going forward (real car)
static double CASTER = 0, START_KICK_B = 0;           // caster: keeps turning after a spin; kick when reversing
static double wheel(int pwm, double gain, double dead = 100) {
  int a = abs(pwm);
  if (a < dead) return 0;
  return (pwm > 0 ? 1 : -1) * gain * VMAX * (a - dead) / (255.0 - dead);
}

struct Result { double headingErr, lateral, estErr, turnDeg, moveDeg, moved, peak, late; bool gaveUp; };
static DriveHold *keep = nullptr;
static double simClock = 0;  // set: runs share one controller (what it learned carries over)
static bool GYRO = false;  // heading from a simulated gyro at 50 Hz instead of LiDAR matching

// Drive `cmds` (char, seconds) and report heading error vs the target the
// controller locked, lateral drift, and estimate error at the end.
static Result run(bool hold, double mountDeg, const char *label, std::vector<std::pair<char, double>> cmds,
                  bool verbose = false) {
  static ScanMatcher sm;
  sm = ScanMatcher();
  DriveHold local;
  DriveHold &h = keep ? *keep : local;
  h.holdOn = hold;
  double peak = 0, late = 0, lockPsi = 0; bool gave = false, wasTracking = false; int spinDir = 0;
  Car c{0, -1.0, M_PI / 2};  // facing +y
  const double L = 0.13;     // wheelbase
  static uint16_t ang[450], dist[450];
  double t = simClock, nextScan = simClock, truthAtLock = c.psi, x0 = c.x;
  const Car start = c;
  sm.update(ang, dist, scan(c, mountDeg, ang, dist));
  double est0 = sm.heading - c.psi * 180 / M_PI;  // estimate offset vs truth
  std::normal_distribution<double> gnoise(0, 0.15);
  auto gyroHeading = [&]() { return c.psi * 180 / M_PI + 0.05 * t + gnoise(rng); };  // drift 0.05 deg/s
  double nextGyro = simClock, vl = 0, vr = 0;
  if (GYRO && keep) {  // a shared controller: the car stood still a moment before this run
    h.setCommand('s', gyroHeading(), true);
    for (int i = 0; i < 25; i++) { h.onHeading(gyroHeading(), true, t, 0); t += 0.02; }
    nextGyro = nextScan = t;
  }
  for (auto &cmd : cmds) {
    if (GYRO) h.gyroGains();
    if (GYRO && getenv("KP")) { h.kp = atof(getenv("KP")); h.kd = atof(getenv("KD")); if (getenv("KI")) h.ki = atof(getenv("KI")); }
    if (GYRO) h.setCommand(cmd.first, gyroHeading(), true);
    else h.setCommand(cmd.first, sm.heading, sm.ok);
    if (cmd.first == 'f' || cmd.first == 'b') { truthAtLock = c.psi; x0 = c.x; peak = 0; late = 0; wasTracking = false; lockPsi = c.psi; }
    double end = t + cmd.second, moveStart = t;
    while (t < end) {
      if (GYRO && t >= nextGyro) { h.onHeading(gyroHeading(), true, t, 0); nextGyro += 0.02; }
      if (t >= nextScan) {
        int n = scan(c, mountDeg, ang, dist);
        sm.update(ang, dist, n);
        if (!GYRO) h.onHeading(sm.heading, sm.ok, t, sm.epoch);
        h.onTravel(sm.step);
        nextScan += 0.1;
        if (verbose) printf("  t=%.1f est %.2f true %.2f err %.2f u %.1f ok %d\n", t, sm.heading,
                            c.psi * 180 / M_PI + est0, h.err, h.u, sm.ok);
      }
      Wheels w = h.wheels(150, 0);
      // left motor weaker; wheels follow the PWM with a lag (TT gear motors ~0.1 s)
      bool fwdR = w.right > 0;
      vl += (wheel(w.left, LEFT_GAIN) - vl) * 0.01 / TAU;
      vr += (wheel(w.right, fwdR ? RIGHT_GAIN_F : 1.0, fwdR ? RIGHT_DEAD : 100) - vr) * 0.01 / TAU;
      double v = (vl + vr) / 2, om = (vr - vl) / L;
      // a bump / the caster catching: a yaw kick 1.0-1.3 s into a move
      if (t - moveStart > 1.0 && t - moveStart < 1.3 && (cmd.first == 'f' || cmd.first == 'b')) om += KICK;
      if (strchr("lrqezc", cmd.first)) spinDir = om > 0.3 ? 1 : (om < -0.3 ? -1 : spinDir);
      if (t - moveStart < 0.5 && (cmd.first == 'f' || cmd.first == 'b')) om += CASTER * spinDir;
      if (t - moveStart < 0.4 && cmd.first == 'b') om += START_KICK_B;
      c.x += v * cos(c.psi) * 0.01; c.y += v * sin(c.psi) * 0.01; c.psi += om * 0.01;
      t += 0.01;
      if (getenv("DBG") && strstr(label, getenv("DBG")) && fmod(t + 1e-6, 0.1) < 0.01)
        printf("    t=%.2f %c psi %+7.1f err %+6.1f u %+6.1f trk %d L %4d R %4d vl %+.2f vr %+.2f\n", t, cmd.first,
               (c.psi - start.psi) * 180 / M_PI, h.err, h.u, h.tracking, w.left, w.right, vl, vr);
      if (cmd.first == 'f' || cmd.first == 'b') {
        double off = fabs(c.psi - truthAtLock) * 180 / M_PI;
        peak = fmax(peak, off);
        if (h.tracking && !wasTracking) lockPsi = c.psi;  // where it locked (after a leftover turn)
        wasTracking = h.tracking;
        if (end - t < 1.5) late = fmax(late, fabs(c.psi - lockPsi) * 180 / M_PI);
        gave = gave || h.gaveUp;
      }
    }
  }
  simClock = t + 0.5;  // time runs on across runs (a shared controller sees one timeline)
  double trueErr = (c.psi - truthAtLock) * 180 / M_PI;
  double dx = c.x - start.x, dy = c.y - start.y;
  double wrapD = [](double a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }((atan2(dy, dx) - start.psi) * 180 / M_PI);
  Result r{trueErr, c.x - x0, (sm.heading - est0) - c.psi * 180 / M_PI, (c.psi - start.psi) * 180 / M_PI, wrapD, hypot(dx, dy), peak, late, gave};
  if (strchr("qezc", cmds[0].first))
    printf("%-34s hold %-3s  turned %+6.1f deg, moved %.2f m toward %+6.1f deg (car frame, left +)\n", label,
           hold ? "ON" : "off", r.turnDeg, r.moved, r.moveDeg);
  else
    printf("%-34s hold %-3s  heading off %+6.1f deg (worst %4.1f, last 1.5 s %4.1f%s)  sideways %+5.2f m  estimate error %+5.2f deg  (keyframes %u, bad matches %u)\n",
           label, hold ? "ON" : "off", r.headingErr, r.peak, r.late, r.gaveUp ? ", GAVE UP" : "", r.lateral, r.estErr, sm.keyframes, sm.fails);
  return r;
}

int main() {
  box(-2, -2.5, 2, 2.5);          // 4 x 5 m room
  box(-1.6, 1.2, -1.0, 1.8);      // furniture, breaks symmetry
  box(1.2, -0.4, 1.9, 0.3);
  box(-1.9, -2.4, -1.3, -1.9);

  int fail = 0;
  auto expect = [&](bool c, const char *what) { if (!c) { printf("  FAIL: %s\n", what); fail++; } };

  if (getenv("VERBOSE")) { run(true, 0, "verbose", {{'f', 3}}, true); return 0; }
  Result a = run(false, 0, "forward 3 s", {{'f', 3}});
  Result b = run(true, 0, "forward 3 s", {{'f', 3}});
  expect(fabs(a.headingErr) > 8, "without hold the weak left motor should pull it off");
  expect(fabs(b.headingErr) < 2.5, "hold should keep heading within 2.5 deg");
  expect(fabs(b.estErr) < 1.0, "heading estimate within 1 deg of truth");

  Result c = run(false, 0, "backward 3 s", {{'b', 3}});
  Result d = run(true, 0, "backward 3 s", {{'b', 3}});
  expect(fabs(c.headingErr) > 8, "backward drifts without hold");
  expect(fabs(d.headingErr) < 2.5, "hold works backward");

  Result e = run(true, 90, "LiDAR mounted 90 deg, forward", {{'f', 3}});
  expect(fabs(e.headingErr) < 2.5, "mount angle must not matter");

  Result f = run(true, 0, "turn left 0.6 s, then forward", {{'l', 0.6}, {'s', 0.3}, {'f', 2.5}});
  expect(fabs(f.headingErr) < 2.5, "new direction locked after a turn");

  Result j = run(true, 0, "arc forward-left 0.8 s, then forward", {{'q', 0.8}, {'s', 0.3}, {'f', 2.5}});
  expect(fabs(j.headingErr) < 2.5, "new direction locked after an arc");
  Result k = run(true, 0, "arc back-right 0.8 s, then back", {{'c', 0.8}, {'b', 2.5}});
  expect(k.late < 2.5, "arc straight into reverse locks too");  // vs where it locked: the turn coasts on ~4 deg first

  // robustness: motors much faster / slower than assumed, bigger mismatch, longer run
  VMAX = 0.9;  Result g = run(true, 0, "fast motors (0.9 m/s), 4 s", {{'f', 4}});
  expect(fabs(g.headingErr) < 2.5, "stable with fast motors");
  VMAX = 0.25; Result h2 = run(true, 0, "slow motors (0.25 m/s), 4 s", {{'f', 4}});
  expect(fabs(h2.headingErr) < 2.5, "works with slow motors");
  VMAX = 0.5; LEFT_GAIN = 0.75; Result i = run(true, 0, "left motor 25% weak, 4 s", {{'f', 4}});
  expect(fabs(i.headingErr) < 2.5, "copes with a big mismatch");
  LEFT_GAIN = 0.90;

  // corners: spin 45 deg, then drive that way (front-left = +45, rear-left = +135, ...)
  for (auto cc : {std::make_pair('q', 45.0), std::make_pair('e', -45.0), std::make_pair('z', 135.0), std::make_pair('c', -135.0)}) {
    char lab[64];
    snprintf(lab, sizeof lab, "%scorner %c 3 s", GYRO ? "GYRO " : "", cc.first);
    Result r = run(true, 0, lab, {{cc.first, 3}});
    double nose = cc.second > 90 ? cc.second - 180 : (cc.second < -90 ? cc.second + 180 : cc.second);
    expect(fabs(r.turnDeg - nose) < 8, "corner: nose turned 45 deg the right way");
    expect(fabs(r.moveDeg - cc.second) < 10 && r.moved > 0.15, "corner: car moved toward that corner");
  }

  // the same checks with a gyro (MPU6050) steering at 50 Hz
  GYRO = true; VMAX = 0.5; LEFT_GAIN = 0.90;
  Result ga = run(false, 0, "GYRO forward 3 s", {{'f', 3}});
  Result gb = run(true, 0, "GYRO forward 3 s", {{'f', 3}});
  expect(fabs(ga.headingErr) > 8 && fabs(gb.headingErr) < 2.0, "gyro: hold beats no hold");
  Result gc = run(true, 0, "GYRO backward 3 s", {{'b', 3}});
  expect(fabs(gc.headingErr) < 2.0, "gyro: backward");
  Result gd = run(true, 0, "GYRO arc then forward", {{'q', 0.8}, {'f', 2.5}});
  expect(fabs(gd.headingErr) < 2.0, "gyro: lock after arc");
  VMAX = 0.9; Result ge = run(true, 0, "GYRO fast motors, 4 s", {{'f', 4}});
  expect(fabs(ge.headingErr) < 2.0, "gyro: fast motors stable");
  VMAX = 0.5; LEFT_GAIN = 0.75; Result gf = run(true, 0, "GYRO left motor 25% weak, 4 s", {{'f', 4}});
  expect(fabs(gf.headingErr) < 2.0, "gyro: big mismatch");
  VMAX = 0.5; LEFT_GAIN = 0.65; Result gg = run(true, 0, "GYRO left motor 35% weak, 4 s", {{'f', 4}});
  expect(fabs(gg.headingErr) < 2.0, "gyro: very big mismatch still held");
  // the motor difference is remembered: the 2nd and 3rd press barely drift
  {
    DriveHold shared; keep = &shared; LEFT_GAIN = 0.75;
    Result p1 = run(true, 0, "GYRO 25% weak, 1st press", {{'s', 0.3}, {'f', 3}});
    Result p2 = run(true, 0, "GYRO 25% weak, 2nd press", {{'s', 0.3}, {'f', 3}});
    Result p3 = run(true, 0, "GYRO 25% weak, 3rd press", {{'s', 0.3}, {'f', 3}});
    Result p4 = run(true, 0, "GYRO 25% weak, back 1st", {{'s', 0.3}, {'b', 3}});
    Result p5 = run(true, 0, "GYRO 25% weak, back 2nd", {{'s', 0.3}, {'b', 3}});
    expect(p3.peak <= p1.peak && p3.peak < 1.5, "learned difference: later presses drift less");
    expect(p5.peak <= p4.peak && p5.peak < 1.5, "learned difference backward too");
    expect(shared.learned[0] > 0.02, "learned forward difference has the right sign (weak left -> left faster)");
    keep = nullptr; LEFT_GAIN = 0.90;
  }
  // a kick while moving (bump, caster catching, ~25 deg/s for 0.3 s): back on
  // the line it started on within 1 cm, forward and backward
  KICK = 1.5;
  for (char d : {'f', 'b'}) {
    Result k = run(true, 0, d == 'f' ? "GYRO kick while driving, fwd 4 s" : "GYRO kick while driving, back 4 s", {{d, 4}});
    printf("    sideways at the end %+.3f m\n", k.lateral);
    expect(fabs(k.lateral) < 0.01 && fabs(k.headingErr) < 2, "back on its line after a kick");
  }
  KICK = 0;
  // what the real car did (recorded 2026-12-20): slow motors (0.3 s), right
  // motor forward ~45 % weaker and stalling below PWM 130, the caster keeps the
  // car turning after a spin, reversing kicks the nose ~10 deg
  {
    TAU = 0.3; RIGHT_GAIN_F = 0.55; RIGHT_DEAD = 130; CASTER = 1.2; START_KICK_B = -0.5; LEFT_GAIN = 1.0;
    // like the real car, which has driven before: the motor difference is learned
    DriveHold shared; keep = &shared;
    run(true, 0, "REAL warm-up forward", {{'f', 3}, {'s', 0.3}, {'f', 3}, {'s', 0.3}, {'f', 3}});
    run(true, 0, "REAL warm-up backward", {{'b', 3}, {'s', 0.3}, {'b', 3}, {'s', 0.3}, {'b', 3}});
    Result r1 = run(true, 0, "REAL spin right, then forward 3 s", {{'r', 0.5}, {'f', 3}});
    expect(!r1.gaveUp && r1.late < 4, "real: after a spin, forward settles straight, never gives up");
    Result r2 = run(true, 0, "REAL spin left, then forward 3 s", {{'l', 0.5}, {'f', 3}});
    expect(!r2.gaveUp && r2.late < 4, "real: after a left spin too");
    Result r3 = run(true, 0, "REAL forward 4 s (weak right motor)", {{'f', 4}});
    expect(r3.late < 3, "real: weak right motor held");
    Result r4 = run(true, 0, "REAL backward 3 s (kick)", {{'b', 3}});
    expect(r4.late < 4, "real: backward does not keep swinging");
    Result r5 = run(true, 0, "REAL corner e, then forward", {{'e', 1.5}, {'f', 3}});
    expect(!r5.gaveUp && r5.late < 4, "real: corner then forward");
    printf("    learned on the modelled real car: forward %+.3f, backward %+.3f\n", shared.learned[0], shared.learned[1]);
    keep = nullptr;
    TAU = 0.1; RIGHT_GAIN_F = 1.0; RIGHT_DEAD = 100; CASTER = 0; START_KICK_B = 0; LEFT_GAIN = 0.90;
  }
  // sluggish motors (twice the lag) must not make the strong gains swing
  TAU = 0.25; LEFT_GAIN = 0.75;
  Result gl = run(true, 0, "GYRO sluggish motors, 25% weak, 4 s", {{'f', 4}});
  expect(fabs(gl.headingErr) < 2.0 && gl.peak < 4.0, "gyro: no swinging with slow motors");
  VMAX = 0.9; Result gm = run(true, 0, "GYRO sluggish + fast motors, 4 s", {{'f', 4}});
  expect(fabs(gm.headingErr) < 2.0 && gm.peak < 4.0, "gyro: no swinging, fast and slow to respond");
  TAU = 0.1; VMAX = 0.5; LEFT_GAIN = 0.90;
  // past 25 deg the move goes uncorrected, but the switch stays on
  {
    DriveHold h; h.setCommand('f', 0, true); h.onHeading(0, true, 0.0f); h.onHeading(0, true, 0.02f);
    h.onHeading(30, true, 0.04f);
    expect(h.gaveUp && h.holdOn && h.u == 0, "give up: this move only, switch stays on");
    h.setCommand('s', 30, true); h.setCommand('f', 30, true);
    expect(!h.gaveUp, "next move corrects again");
  }
  // corners: spin 45 deg, then drive that way (front-left = +45, rear-left = +135, ...)
  for (auto cc : {std::make_pair('q', 45.0), std::make_pair('e', -45.0), std::make_pair('z', 135.0), std::make_pair('c', -135.0)}) {
    char lab[64];
    snprintf(lab, sizeof lab, "%scorner %c 3 s", GYRO ? "GYRO " : "", cc.first);
    Result r = run(true, 0, lab, {{cc.first, 3}});
    double nose = cc.second > 90 ? cc.second - 180 : (cc.second < -90 ? cc.second + 180 : cc.second);
    expect(fabs(r.turnDeg - nose) < 8, "corner: nose turned 45 deg the right way");
    expect(fabs(r.moveDeg - cc.second) < 10 && r.moved > 0.15, "corner: car moved toward that corner");
  }
  GYRO = false;

  // nav: the PC says where to point; turn there, then drive there, with real
  // lag, and even while something drags the car right
  for (double drag : {0.0, -0.9}) {
    DriveHold h; h.gyroGains();
    double psi = 0, vl = 0, vr = 0, x = 0, y = 0, worst = 0;
    int spins = 0; bool was = false;
    for (int k = 0; k < 500; k++) {  // 5 s at 100 Hz
      double hd = psi * 180 / M_PI;
      if (k % 10 == 0) h.setNav(90, 1, hd, 200);
      if (k % 2 == 0) h.onHeading(hd, true, k * 0.01f);
      if (h.navSpin && !was) spins++;
      was = h.navSpin;
      Wheels w = h.wheels(200, 0);
      vl += (wheel(w.left, 1.0) - vl) * 0.01 / 0.2; vr += (wheel(w.right, 0.85) - vr) * 0.01 / 0.2;
      psi += ((vr - vl) / 0.13 + (h.navSpin ? 0 : drag)) * 0.01;
      x += (vl + vr) / 2 * cos(psi) * 0.01; y += (vl + vr) / 2 * sin(psi) * 0.01;
      if (k > 250) worst = fmax(worst, fabs(psi * 180 / M_PI - 90));
    }
    printf("nav: turn 90 and drive, drag %.1f: worst %.1f deg off after 2.5 s, went %.2f m that way, %.2f m sideways, %d spins\n", drag, worst, y, x, spins);
    expect(worst < 6 && y > 0.6 && fabs(x) < 0.25, "nav: ends up driving the ordered way");
    h.blocked = true; h.onHeading(psi * 180 / M_PI, true, 5.0f);
    Wheels w = h.wheels(200, 0); expect(w.left == 0 && w.right == 0, "nav: waits when something is in front");
    h.setNav(90, -1, psi * 180 / M_PI, 200); h.onHeading(psi * 180 / M_PI, true, 5.02f);
    w = h.wheels(200, 0); expect(w.left < 0 && w.right < 0, "nav: may still back away");
    h.setCommand('s', 0, true); w = h.wheels(200, 0); expect(w.left == 0 && w.right == 0, "nav: stop stops");
  }
  // the page is told when full correction does not bring the car back
  {
    DriveHold h; h.gyroGains(); h.setCommand('f', 0, true);
    float t = 0, hd = 0;
    for (int k = 0; k < 100; k++) { t += 0.02f; hd -= 0.3f; h.onHeading(hd, true, t); }  // dragged right, 15 deg/s
    expect(h.pull == -1, "dragged right at full correction: reported");
    h.setCommand('s', hd, true); expect(h.pull == 0, "cleared by the next command");
    h.setCommand('f', hd, true); float start = hd;
    for (int k = 0; k < 100; k++) { t += 0.02f; hd = start + (k < 10 ? k * 1.0f : fmaxf(0, 10 - (k - 10) * 0.5f)); h.onHeading(hd, true, t); }
    expect(h.pull == 0, "a short kick that comes back is not reported");
  }
  // the self-test runs every step once, ends by itself, never restarts on a
  // late keep-alive, and stops without keep-alives
  {
    SelfTest st; int l, r, reports = 0, last = -1; uint32_t t = 1000;
    st.start(t);
    for (; t < 60000 && st.running; t += 4) {
      if (t % 152 == 0) st.keepAlive(t);
      if (st.tick(t, 1.0f, 0, l, r)) { reports++; last = st.rep.i; }
    }
    printf("self-test: %d reports in %.1f s\n", reports, (t - 1000) / 1000.0);
    expect(reports == SelfTest::STEPS && last == SelfTest::STEPS - 1, "self-test reports every step once");
    st.keepAlive(t); st.tick(t, 0, 0, l, r);
    expect(!st.running && l == 0 && r == 0, "a late keep-alive does not start it again");
    st.start(t); uint32_t t1 = t; bool moved = false;
    for (; t < t1 + 5000; t += 4) { if (t < t1 + 2500) st.keepAlive(t); st.tick(t, 0, 0, l, r); if (l) moved = true;
      if (t > t1 + 3200) expect(l == 0 && r == 0, "no keep-alive: wheels off"); }
    expect(moved && !st.running, "stops when the page goes quiet");
  }
  // both wheels always run on a straight move, even at the largest correction
  {
    DriveHold h; h.gyroGains(); h.setCommand('f', 0, true); h.onHeading(0, true, 0.02f);
    for (int k = 2; k < 200; k++) h.onHeading(-60, true, k * 0.02f);
    Wheels w = h.wheels(160, 0);
    expect(w.left == 120 && w.right == 255, "largest correction: 120 / 255, no wheel stopped");
    h.onHeading(0, true, 4.02f); h.onHeading(0, true, 4.04f); h.onHeading(0, true, 4.06f);
    expect(fabsf(h.u) < 25, "no windup: the correction is gone soon after the error is");
  }

  printf(fail ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", fail);
  return fail != 0;
}
