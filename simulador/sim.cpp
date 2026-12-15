// Harness: compiles the REAL sketch (included below) against simulated hardware.
// usage: sim seed spacing cell nObst [verbose] [padOff]
#include "arduino_stub.h"
#ifndef SKETCH_PATH
#define SKETCH_PATH "/home/claude/laberinto_busqueda.ino"
#endif
#include SKETCH_PATH
#include <set>
#include <queue>
#include <string>

static bool verbose = false;

struct Stats {
  int fase = 0;
  int llegadas[6] = {0};
  int bloqueos[6] = {0};
  int mismatch = 0;
  int falseBlocks = 0;
  bool fallo = false; int falloCod = 0;
  bool metaOk = false, metaWrong = false;
  int girosFallidos = 0;
  int perdidos = 0;
} st;

static std::set<int> trueBlocked;   // key = node*4+dir (both directions stored)
static int trueGX, trueGY;

static int nodeOf(int x, int y) { return y * ANCHO + x; }

void simEvent(int tipo, int dato) {
  double C = mundo.C;
  double nx = std::round(mundo.x / C), ny = std::round(mundo.y / C);
  double dx = mundo.x - nx * C, dy = mundo.y - ny * C;
  if (verbose) {
    const char* nombres[] = {"?", "DUR", "LLEGADA", "GIRO", "BLOQUEO", "META", "PERDIDO", "ENCONTRO", "FASE", "FALLO"};
    printf("[%6.1fs] %-8s dato=%3d  pos=(%.1f,%.1f) th=%.0f\n", mundo.nowUs / 1e6, nombres[tipo < 10 ? tipo : 0], dato,
           mundo.x, mundo.y, std::fmod(mundo.th * 180 / M_PI + 3600, 360.0));
  }
  switch (tipo) {
    case EV_FASE: st.fase = dato; break;
    case EV_LLEGADA: {
      st.llegadas[st.fase]++;
      int fx = dato % ANCHO, fy = dato / ANCHO;
      if ((int)nx != fx || (int)ny != fy || std::hypot(dx, dy) > 6.0) {
        st.mismatch++;
        if (verbose) printf("   !! MISMATCH: firmware (%d,%d) truth nearest (%d,%d) off %.1f cm\n", fx, fy, (int)nx, (int)ny, std::hypot(dx, dy));
      }
    } break;
    case EV_BLOQUEO:
      st.bloqueos[st.fase]++;
      if (!trueBlocked.count(dato)) { st.falseBlocks++; if (verbose) printf("   !! false block\n"); }
      break;
    case EV_META:
      if (dato % ANCHO == trueGX && dato / ANCHO == trueGY) st.metaOk = true; else st.metaWrong = true;
      break;
    case EV_GIRO: if (dato >= 10) st.girosFallidos++; break;
    case EV_PERDIDO: st.perdidos++; break;
    case EV_FALLO: st.fallo = true; st.falloCod = dato; break;
  }
}

// BFS on the TRUE map (all true obstacles known); returns shortest length or -1
static int trueShortest(int sx, int sy, int gx, int gy) {
  std::vector<int> dist(ANCHO * ALTO, -1);
  std::queue<int> q;
  dist[nodeOf(sx, sy)] = 0; q.push(nodeOf(sx, sy));
  while (!q.empty()) {
    int n = q.front(); q.pop();
    int x = n % ANCHO, y = n / ANCHO;
    for (int d = 0; d < 4; d++) {
      int nx = x + DX[d], ny = y + DY[d];
      if (nx < 0 || nx >= ANCHO || ny < 0 || ny >= ALTO) continue;
      if (trueBlocked.count(n * 4 + d)) continue;
      int m = nodeOf(nx, ny);
      if (dist[m] < 0) { dist[m] = dist[n] + 1; q.push(m); }
    }
  }
  return dist[nodeOf(gx, gy)];
}

int main(int argc, char** argv) {
  int seed = argc > 1 ? atoi(argv[1]) : 1;
  double spacing = argc > 2 ? atof(argv[2]) : 3.0;
  double cell = argc > 3 ? atof(argv[3]) : 30.0;
  int nObst = argc > 4 ? atoi(argv[4]) : 2;
  verbose = argc > 5 && atoi(argv[5]) != 0;
  bool padOff = argc > 6 && atoi(argv[6]) != 0;
  if (argc > 7) mundo.ext = atof(argv[7]);
  if (getenv("GAIN")) mundo.gain = atof(getenv("GAIN"));
  if (getenv("NOISE")) mundo.noise = atof(getenv("NOISE"));
  if (getenv("TAPE")) mundo.halfTape = atof(getenv("TAPE")) / 2;
  if (getenv("SPOT")) mundo.spot = atof(getenv("SPOT"));
  Serial.on = verbose;
  if (getenv("TRACE_FROM")) { traceFrom = atof(getenv("TRACE_FROM")); traceTo = atof(getenv("TRACE_TO")); }

  std::mt19937 rng(seed * 7919 + 13);
  mundo.rng.seed(seed);
  mundo.W = ANCHO; mundo.H = ALTO; mundo.C = cell; mundo.spacing = spacing;
  // with a very narrow spacing, shrink the sensor spot a little (otherwise it reads black while centred)
  if (spacing < 2.6 && !getenv("SPOT")) mundo.spot = 0.12;

  // goal: random node other than the start
  do { trueGX = rng() % ANCHO; trueGY = rng() % ALTO; } while (trueGX == 0 && trueGY == 0);
  if (getenv("GOALX")) { trueGX = atoi(getenv("GOALX")); trueGY = atoi(getenv("GOALY")); }
  mundo.metaX = trueGX; mundo.metaY = trueGY; mundo.pad = true;

  // obstacles on random edges, keeping the goal reachable
  for (int tries = 0; tries < 200; tries++) {
    mundo.obst.clear(); trueBlocked.clear();
    int placed = 0, guard = 0;
    while (placed < nObst && guard++ < 500) {
      int x = rng() % ANCHO, y = rng() % ALTO, d = rng() % 4;
      int nx = x + DX[d], ny = y + DY[d];
      if (nx < 0 || nx >= ANCHO || ny < 0 || ny >= ALTO) continue;
      int key = nodeOf(x, y) * 4 + d;
      if (trueBlocked.count(key)) continue;
      double f = 0.45 + 0.10 * ((rng() % 1000) / 1000.0);
      double ox = (x + (nx - x) * f) * cell, oy = (y + (ny - y) * f) * cell;
      mundo.obst.push_back({ox, oy, 3.0});
      trueBlocked.insert(key);
      trueBlocked.insert(nodeOf(nx, ny) * 4 + ((d + 2) & 3));
      placed++;
    }
    if (trueShortest(0, 0, trueGX, trueGY) > 0) break;
  }
  int opt = trueShortest(0, 0, trueGX, trueGY);
  if (padOff) mundo.pad = false;

  bool timeout = false;
  try {
    setup();
    loop();
  } catch (SimFin&) {
  } catch (SimTimeout&) {
    timeout = true;
  }

  double gx = trueGX * cell, gy = trueGY * cell;
  double dist = std::hypot(mundo.x - gx, mundo.y - gy);
  const char* res;
  if (timeout) res = "TIMEOUT";
  else if (st.fallo) res = "FALLO";
  else if (st.fase == 0) res = "NO_ARRANCO";
  else if (st.fase == 4 && dist < 6.0) res = "OK";
  else res = "FIN_FUERA";

  printf("seed=%d sp=%.1f C=%.0f obst=%d goal=(%d,%d) %-10s t=%5.0fs opt=%d ph1=%d ph2=%d ph3=%d blq=%d/%d/%d mism=%d falseblk=%d giroFail=%d perd=%d metaOk=%d metaBad=%d%s\n",
         seed, spacing, cell, nObst, trueGX, trueGY, res, mundo.nowUs / 1e6, opt,
         st.llegadas[1], st.llegadas[2], st.llegadas[3], st.bloqueos[1], st.bloqueos[2], st.bloqueos[3],
         st.mismatch, st.falseBlocks, st.girosFallidos, st.perdidos, st.metaOk, st.metaWrong,
         st.fallo ? (std::string(" fallo=") + std::to_string(st.falloCod)).c_str() : "");
  return 0;
}
