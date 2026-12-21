// Heading from LiDAR scan matching (2D point-to-point ICP), no Arduino deps.
//
// Each new turn is matched against a keyframe turn. The match gives the
// rotation + translation of the car since the keyframe, so heading does not
// drift while the keyframe stays in view; when the car has moved or turned
// far enough, the current turn becomes the new keyframe.
//
// Frame: x = LiDAR right, y = LiDAR 0 deg, z up. LD19 angles run clockwise
// seen from above, so a point at angle a is (d sin a, d cos a). Heading is
// counter-clockwise positive (car turned LEFT = heading went UP), degrees.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#ifndef LIDAR_CLOCKWISE
#define LIDAR_CLOCKWISE 1  // flip to 0 if turning the car left makes heading go DOWN
#endif

struct Pt { float x, y; };

class ScanMatcher {
 public:
  static const int MAX_N = 260;  // points per turn (~every 2nd of ~450): fast enough on the ESP32

  // Result of the last update()
  float heading = 0;       // deg, CCW+, since power-on (only differences matter)
  float matchMs = 0;       // time ICP took, filled in by the caller
  float rms = 0;           // m, residual of the last match
  int inliers = 0;         // matched point pairs
  bool ok = false;         // last match trusted
  float posX = 0, posY = 0;  // m, LiDAR position since power-on (same frame as heading 0)
  float step = 0;          // m the LiDAR moved since the turn before (0 if not trusted)
  uint32_t epoch = 0;      // bumps when heading continuity was lost (re-lock targets)
  uint32_t keyframes = 0, fails = 0;

  // angles in 0.01 deg, distances in mm, n points of one turn (any order).
  // Returns true if the heading was updated from a trusted match.
  bool update(const uint16_t *angle, const uint16_t *dist, int n) {
    curN = toPoints(angle, dist, n, cur);
    step = 0;
    if (curN < MIN_PTS) { ok = false; fails++; return false; }
    if (keyN < MIN_PTS) { makeKeyframe(); ok = true; return true; }

    // First guess: keep turning/moving like between the last two turns.
    float th = relTh + velTh, tx = relX + velX, ty = relY + velY;
    ok = icp(th, tx, ty);
    // Fast turn: try other starting angles around the last estimate.
    for (int k = 1; !ok && k <= 6; k++)
      for (int sgn = -1; sgn <= 1 && !ok; sgn += 2) {
        th = relTh + sgn * k * 0.0873f; tx = relX; ty = relY;  // 5 deg steps, +-30 deg
        ok = icp(th, tx, ty);
      }
    if (!ok) {
      fails++;
      if (++failRow >= 5) {  // lost for half a second: start over, heading jumps
        makeKeyframe(); failRow = 0; velTh = velX = velY = 0; epoch++;
      }
      return false;
    }
    failRow = 0;
    if (justKeyframed) { velTh = th; velX = tx; velY = ty; justKeyframed = false; }
    else { velTh = th - relTh; velX = tx - relX; velY = ty - relY; }
    relTh = th; relX = tx; relY = ty;
    step = sqrtf(velX * velX + velY * velY);
    heading = keyHeading + th * 57.29578f;
    float kc = cosf(keyHeading * 0.0174533f), ks = sinf(keyHeading * 0.0174533f);
    posX = keyX + kc * tx - ks * ty; posY = keyY + ks * tx + kc * ty;
    if (fabsf(th) > 0.26f || tx * tx + ty * ty > 0.25f * 0.25f) makeKeyframe();
    return true;
  }

 private:
  static const int MIN_PTS = 40;
  static constexpr float CELL = 0.15f;  // NN grid cell, m
  static const int G = 112;              // grid is G x G cells = +-8.4 m
  Pt cur[MAX_N], key[MAX_N];
  int curN = 0, keyN = 0, failRow = 0;
  int16_t head[G * G];  // first key point in each cell, -1 = empty
  int16_t next[MAX_N];
  float keyX = 0, keyY = 0, keyHeading = 0, relTh = 0, relX = 0, relY = 0;
  float velTh = 0, velX = 0, velY = 0;  // change per turn, for the next first guess
  bool justKeyframed = false;

  static int toPoints(const uint16_t *angle, const uint16_t *dist, int n, Pt *out) {
    int m = 0;
    // keep at most MAX_N points, evenly thinned
    int step = n > MAX_N ? (n + MAX_N - 1) / MAX_N : 1;
    for (int i = 0; i < n && m < MAX_N; i += step) {
      if (dist[i] < 80 || dist[i] > 8000) continue;  // skip own body and far noise
      float a = angle[i] * (0.01f * 0.0174533f), d = dist[i] * 0.001f;
#if LIDAR_CLOCKWISE
      out[m++] = {d * sinf(a), d * cosf(a)};
#else
      out[m++] = {-d * sinf(a), d * cosf(a)};
#endif
    }
    return m;
  }

  static int cellOf(float x, float y) {
    int cx = (int)floorf(x / CELL) + G / 2, cy = (int)floorf(y / CELL) + G / 2;
    if (cx < 0 || cy < 0 || cx >= G || cy >= G) return -1;
    return cy * G + cx;
  }

  void makeKeyframe() {
    memcpy(key, cur, curN * sizeof(Pt));
    keyN = curN;
    keyHeading = heading; keyX = posX; keyY = posY;
    // carry the motion over in the new keyframe's frame (rotation only matters much)
    relTh = relX = relY = 0;
    justKeyframed = true;
    for (int i = 0; i < G * G; i++) head[i] = -1;
    for (int i = 0; i < keyN; i++) {
      int c = cellOf(key[i].x, key[i].y);
      next[i] = -1;
      if (c < 0) continue;
      next[i] = head[c];
      head[c] = i;
    }
    keyframes++;
  }

  // Nearest keyframe point to (x, y) within maxD; returns index or -1.
  int nearest(float x, float y, float maxD, float &bestD2) const {
    int cx = (int)floorf(x / CELL) + G / 2, cy = (int)floorf(y / CELL) + G / 2;
    int best = -1;
    bestD2 = maxD * maxD;
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        int gx = cx + dx, gy = cy + dy;
        if (gx < 0 || gy < 0 || gx >= G || gy >= G) continue;
        for (int i = head[gy * G + gx]; i >= 0; i = next[i]) {
          float ex = key[i].x - x, ey = key[i].y - y, d2 = ex * ex + ey * ey;
          if (d2 < bestD2) { bestD2 = d2; best = i; }
        }
      }
    return best;
  }

  // Find th, tx, ty so that key ~= R(th) * cur + t. Returns true if trusted.
  bool icp(float &th, float &tx, float &ty) {
    float maxD = 0.30f;
    for (int it = 0; it < 30; it++) {
      float c = cosf(th), s = sinf(th);
      float spx = 0, spy = 0, sqx = 0, sqy = 0;
      int m = 0;
      static int pi[MAX_N], qi[MAX_N];
      for (int i = 0; i < curN; i++) {
        float x = c * cur[i].x - s * cur[i].y + tx, y = s * cur[i].x + c * cur[i].y + ty, d2;
        int j = nearest(x, y, maxD, d2);
        if (j < 0) continue;
        pi[m] = i; qi[m] = j; m++;
        spx += cur[i].x; spy += cur[i].y; sqx += key[j].x; sqy += key[j].y;
      }
      inliers = m;
      if (m < MIN_PTS) return false;
      float px = spx / m, py = spy / m, qx = sqx / m, qy = sqy / m;
      float sc = 0, ss = 0;  // closed-form 2D rotation (float: the S3 has no double FPU)
      for (int k = 0; k < m; k++) {
        float ax = cur[pi[k]].x - px, ay = cur[pi[k]].y - py;
        float bx = key[qi[k]].x - qx, by = key[qi[k]].y - qy;
        sc += ax * bx + ay * by;
        ss += ax * by - ay * bx;
      }
      float nth = atan2f(ss, sc);
      float nc = cosf(nth), ns = sinf(nth);
      float ntx = qx - (nc * px - ns * py), nty = qy - (ns * px + nc * py);
      float dth = fabsf(nth - th), dt = fabsf(ntx - tx) + fabsf(nty - ty);
      th = nth; tx = ntx; ty = nty;
      if (maxD > 0.08f) maxD *= 0.8f;  // tighten the gate as it converges
      if (dth < 0.0002f && dt < 0.0005f && maxD <= 0.08f) break;
    }
    // residual with the final pose, tight gate
    float c = cosf(th), s = sinf(th);
    float e = 0;
    int m = 0;
    for (int i = 0; i < curN; i++) {
      float x = c * cur[i].x - s * cur[i].y + tx, y = s * cur[i].x + c * cur[i].y + ty, d2;
      if (nearest(x, y, 0.10f, d2) >= 0) { e += d2; m++; }
    }
    inliers = m;
    rms = m ? sqrtf(e / m) : 1;
    // point-to-point residual grows with point spacing (far walls), so the
    // inlier share is the main test and the rms limit is loose
    return m >= MIN_PTS && m >= curN * 4 / 10 && rms < 0.08f;
  }
};
