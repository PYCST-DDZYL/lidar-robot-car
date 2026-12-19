// LD19 / LDROBOT D500 (STL-19P) packet parser: 230400 baud, 47-byte packets.
//
//  0     0x54 header        1     0x2C (12 points)
//  2-3   speed, deg/s       4-5   start angle, 0.01 deg
//  6-41  12 x {distance mm (u16), intensity (u8)}
//  42-43 end angle, 0.01 deg   44-45 timestamp ms   46  CRC8 of bytes 0-45
//
// Points are grouped into full turns: a scan ends when the angle wraps
// back past 0. All multi-byte fields are little-endian.
#pragma once
#include <Arduino.h>

struct LidarPoint {
  uint16_t angle;  // 0.01 deg, 0..35999, clockwise seen from above
  uint16_t dist;   // mm, 0 = no return
  uint8_t intensity;
};

class Ld19 {
 public:
  static const int MAX_PTS = 700;  // ~450 per turn at 10 Hz; headroom for slow spin

  // Feed one byte from the serial port. Returns true when a full turn is
  // ready in scan()/scanCount(); it stays valid until the next true.
  bool feed(uint8_t b) {
    if (len == 0 && b != 0x54) return false;
    if (len == 1 && b != 0x2C) { len = (b == 0x54) ? 1 : 0; return false; }
    buf[len++] = b;
    if (len < 47) return false;
    len = 0;
    if (crc8(buf, 46) != buf[46]) { crcErrors++; return false; }
    packets++;
    return addPacket();
  }

  const LidarPoint *scan() const { return done; }
  int scanCount() const { return doneN; }
  uint16_t speed() const { return lastSpeed; }  // deg/s, ~3600 at 10 Hz
  uint32_t packets = 0, crcErrors = 0, scans = 0;

 private:
  uint8_t buf[47];
  int len = 0;
  LidarPoint work[MAX_PTS], done[MAX_PTS];
  int workN = 0, doneN = 0;
  int32_t prevAngle = -1;
  uint16_t lastSpeed = 0;

  static uint16_t u16(const uint8_t *p) { return p[0] | (p[1] << 8); }

  static uint8_t crc8(const uint8_t *p, int n) {
    static uint8_t table[256];
    static bool ready = false;
    if (!ready) {  // CRC-8, polynomial 0x4D, MSB first, init 0 (LD19 spec)
      for (int i = 0; i < 256; i++) {
        uint8_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 0x80) ? (c << 1) ^ 0x4D : c << 1;
        table[i] = c;
      }
      ready = true;
    }
    uint8_t c = 0;
    while (n--) c = table[c ^ *p++];
    return c;
  }

  bool addPacket() {
    lastSpeed = u16(buf + 2);
    int32_t start = u16(buf + 4), end = u16(buf + 42);
    int32_t span = (end - start + 36000) % 36000;
    if (span > 3000) return false;  // nonsense angles, drop the packet
    bool finished = false;
    for (int i = 0; i < 12; i++) {
      int32_t a = (start + span * i / 11) % 36000;
      if (prevAngle >= 0 && a < prevAngle - 18000) {  // wrapped past 0: turn done
        memcpy(done, work, workN * sizeof(LidarPoint));
        doneN = workN;
        workN = 0;
        scans++;
        finished = true;
      }
      prevAngle = a;
      const uint8_t *p = buf + 6 + i * 3;
      if (workN < MAX_PTS) work[workN++] = {(uint16_t)a, u16(p), p[2]};
    }
    return finished;
  }
};

// One binary WebSocket message per turn, little-endian (decoded by pc/lidar_view.py):
//   "LD" | version u8 (=1) | reserved u8 | seq u16 | speed deg/s u16 | count u16
//   then count x { angle 0.01 deg u16, distance mm u16, intensity u8 }
// Points with no return (distance 0) are left out. Returns the message length.
const int LIDAR_MSG_MAX = 10 + Ld19::MAX_PTS * 5;
inline int packScan(const Ld19 &l, uint16_t seq, uint8_t *msg) {
  const LidarPoint *pts = l.scan();
  int n = 0;
  uint8_t *q = msg + 10;
  for (int i = 0; i < l.scanCount(); i++) {
    if (pts[i].dist == 0) continue;
    q[0] = pts[i].angle; q[1] = pts[i].angle >> 8;
    q[2] = pts[i].dist;  q[3] = pts[i].dist >> 8;
    q[4] = pts[i].intensity;
    q += 5; n++;
  }
  uint16_t sp = l.speed();
  uint8_t h[10] = {'L', 'D', 1, 0, (uint8_t)seq, (uint8_t)(seq >> 8),
                   (uint8_t)sp, (uint8_t)(sp >> 8), (uint8_t)n, (uint8_t)(n >> 8)};
  memcpy(msg, h, 10);
  return 10 + n * 5;
}
