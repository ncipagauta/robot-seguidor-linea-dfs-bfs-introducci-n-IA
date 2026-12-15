// Minimal Arduino + AFMotor + EEPROM stubs with a kinematic robot/line-sensor simulation.
// Units: cm, seconds. Time is virtual: every API call advances the clock.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <random>
#include <algorithm>

typedef uint8_t byte;
class __FlashStringHelper;
#define F(x) (reinterpret_cast<const __FlashStringHelper*>(x))
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define INPUT 0
#define OUTPUT 1
#define HIGH 1
#define LOW 0
#define FORWARD 1
#define BACKWARD 2
#define BRAKE 3
#define RELEASE 4

struct SimFin {};
struct SimTimeout {};

void simEvent(int tipo, int dato);   // defined by the harness

struct Obst { double x, y, half; };

struct Mundo {
  // ---- geometry ----
  int W = 4, H = 4;
  double C = 30.0;                 // cell length
  double halfTape = 0.8;           // tape half-width (1.6 cm tape)
  double spot = 0.25;              // sensor spot radius
  double spacing = 3.0;            // distance between the two line sensors
  double sensL = 7.0;              // sensors ahead of the axle
  double usL = 8.0;                // ultrasonic ahead of the axle
  double noise = 0.08;             // threshold jitter (cm)
  double ext = 10.0;               // tape stubs beyond the outer nodes
  bool pad = true;
  int metaX = 3, metaY = 3;
  double padHalf = 3.5;            // 7x7 cm pad
  std::vector<Obst> obst;
  // ---- robot ----
  double x = 0, y = 0, th = M_PI / 2;
  double vl = 0, vr = 0, tl = 0, tr = 0;
  int spd[3] = {0, 0, 0};
  int mode[3] = {RELEASE, RELEASE, RELEASE};
  double wheelBase = 10.0, gain = 0.16;   // speed 100 -> 16 cm/s ; pivot 130 -> ~238 deg/s
  double pathLen = 0;
  // ---- clock ----
  long long nowUs = 0;
  long long limitUs = 1500LL * 1000000LL;
  long long idleUs = 0;
  std::mt19937 rng{1};
  std::normal_distribution<double> nd{0.0, 1.0};

  void retarget(int m) {
    double t = 0;
    if (spd[m] >= 40) {            // deadzone below ~40
      if (mode[m] == FORWARD) t = gain * spd[m];
      else if (mode[m] == BACKWARD) t = -gain * spd[m];
    }
    if (m == 1) tl = t; else tr = t;
  }

  void step(long long us) {
    while (us > 0) {
      long long s = us > 500 ? 500 : us;
      double dt = s * 1e-6;
      double aL = 1 - std::exp(-dt / (tl == 0 ? 0.03 : 0.05));
      double aR = 1 - std::exp(-dt / (tr == 0 ? 0.03 : 0.05));
      vl += (tl - vl) * aL;
      vr += (tr - vr) * aR;
      double v = (vl + vr) / 2, w = (vr - vl) / wheelBase;
      x += v * std::cos(th) * dt;
      y += v * std::sin(th) * dt;
      th += w * dt;
      pathLen += std::fabs(v) * dt;
      nowUs += s;
      us -= s;
      if (tl == 0 && tr == 0 && std::fabs(vl) < 0.05 && std::fabs(vr) < 0.05) idleUs += s;
      else idleUs = 0;
      if (idleUs > 20000000LL) throw SimFin();
      if (nowUs > limitUs) throw SimTimeout();
    }
  }

  static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

  double distTape(double px, double py) {
    int i = (int)std::lround(px / C); i = std::max(0, std::min(W - 1, i));
    double lx = i * C;
    double yy = clampd(py, -ext, (H - 1) * C + ext);
    double d1 = std::hypot(px - lx, py - yy);
    int j = (int)std::lround(py / C); j = std::max(0, std::min(H - 1, j));
    double ly = j * C;
    double xx = clampd(px, -ext, (W - 1) * C + ext);
    double d2 = std::hypot(px - xx, py - ly);
    return std::min(d1, d2);
  }

  bool black(double px, double py) {
    if (pad) {
      double gx = metaX * C, gy = metaY * C;
      if (std::fabs(px - gx) <= padHalf + spot && std::fabs(py - gy) <= padHalf + spot) return true;
    }
    return distTape(px, py) <= halfTape + spot + noise * nd(rng);
  }

  bool sensor(int which) {   // 0 = left (A2), 1 = right (A3)
    double hx = std::cos(th), hy = std::sin(th);
    double lx = -hy, ly = hx;
    double lat = (which == 0 ? 1 : -1) * spacing / 2;
    return black(x + sensL * hx + lat * lx, y + sensL * hy + lat * ly);
  }

  double ultra() {   // cm to nearest obstacle in a ~10 deg cone, or -1
    double hx = std::cos(th), hy = std::sin(th);
    double lx = -hy, ly = hx;
    double sx = x + usL * hx, sy = y + usL * hy;
    double best = -1;
    for (auto& o : obst) {
      double rx = o.x - sx, ry = o.y - sy;
      double a = rx * hx + ry * hy, b = rx * lx + ry * ly;
      if (a > 0 && std::fabs(b) <= o.half + a * 0.18) {
        double d = std::max(a - o.half, 2.0);
        if (best < 0 || d < best) best = d;
      }
    }
    return best;
  }
};

inline Mundo mundo;
inline double traceFrom = -1, traceTo = -1;
inline long long lastTraceUs = -1000000;


// ---------- Arduino API ----------
inline unsigned long millis() { mundo.step(10); return (unsigned long)(mundo.nowUs / 1000); }
inline unsigned long micros() { mundo.step(10); return (unsigned long)mundo.nowUs; }
inline void delay(unsigned long ms) { mundo.step((long long)ms * 1000); }
inline void delayMicroseconds(unsigned int us) { mundo.step(us); }
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) { mundo.step(10); }
inline int digitalRead(int pin) {
  mundo.step(30);
  int r = 0;
  if (pin == A2) r = mundo.sensor(0) ? 1 : 0;
  if (pin == A3) r = mundo.sensor(1) ? 1 : 0;
  if (traceFrom >= 0 && mundo.nowUs / 1e6 >= traceFrom && mundo.nowUs / 1e6 <= traceTo && pin == A2 && mundo.nowUs - lastTraceUs >= 40000) {
    lastTraceUs = mundo.nowUs;
    printf("  t=%.2f pos=(%.1f,%.1f) th=%.0f  L=%d R=%d  motors L=%d/%d R=%d/%d\n", mundo.nowUs / 1e6, mundo.x, mundo.y,
           std::fmod(mundo.th * 180 / M_PI + 3600, 360.0), r, mundo.sensor(1) ? 1 : 0,
           mundo.mode[1], mundo.spd[1], mundo.mode[2], mundo.spd[2]);
  }
  return r;
}
inline unsigned long pulseIn(int, int, unsigned long timeoutUs) {
  double d = mundo.ultra();
  if (d < 0 || d / 0.017 > (double)timeoutUs) { mundo.step(timeoutUs); return 0; }
  double t = d / 0.017;
  mundo.step((long long)t);
  return (unsigned long)t;
}

class AF_DCMotor {
  int num;
 public:
  AF_DCMotor(uint8_t n, uint8_t = 0) : num(n) {}
  void setSpeed(uint8_t s) { mundo.step(100); mundo.spd[num] = s; mundo.retarget(num); }
  void run(uint8_t c) { mundo.step(100); mundo.mode[num] = c; mundo.retarget(num); }
};

struct SerialStub {
  bool on = false;
  void begin(long) {}
  void print(const __FlashStringHelper* s) { if (on) fputs((const char*)s, stdout); }
  void print(const char* s) { if (on) fputs(s, stdout); }
  void print(char c) { if (on) fputc(c, stdout); }
  void print(int v) { if (on) printf("%d", v); }
  void print(unsigned v) { if (on) printf("%u", v); }
  void print(long v) { if (on) printf("%ld", v); }
  void print(unsigned long v) { if (on) printf("%lu", v); }
  void print(double v) { if (on) printf("%.2f", v); }
  template <typename T> void println(T v) { print(v); if (on) fputc('\n', stdout); }
  void println() { if (on) fputc('\n', stdout); }
};
inline SerialStub Serial;

struct EEPROMStub {
  uint8_t mem[1024];
  EEPROMStub() { memset(mem, 0xFF, sizeof mem); }
  uint8_t read(int a) { return mem[a]; }
  void update(int a, uint8_t v) {
    if (mem[a] != v) mem[a] = v;
    if (a >= 3 && ((a - 3) & 3) == 3) simEvent(mem[a - 1], mem[a]);
  }
};
inline EEPROMStub EEPROM;
